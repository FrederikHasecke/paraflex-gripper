"""Fit the fin touch calibration from a recorded run, and apply it.

Terms used throughout:
  B         field at a sensor (mT, 3 axes), multiplied by the fin's magnet
            polarity so that both fins read alike ("canonical")
  B0(pos)   canonical field with nothing touching the fin, as a function of the
            gripper servo position: the other fin's magnet moves with the jaws
  dB        B - B0(pos); |dB| is what the fin's deformation adds
  squeeze   jaw travel past first touch (mm per jaw), from the servo position
  load      servo Present_Load above its free-motion value (0.1 % of max torque)
Contact "truth" comes from the servo: the jaw stops following the command.
"""

import csv
import datetime
import json
import math
import os

import numpy as np

FORMAT = "paraflex-fin-touch/2"
# From simulation/README.md: jaw travel 26.7 mm over 2.303 rad (0-100 %), relaxed fin
# tips touch at a jaw opening of 0 and the holders reach -1.7 mm at 0 %.
PINION_RADIUS_MM = 11.60
MM_PER_TICK = PINION_RADIUS_MM * 2 * math.pi / 4096
JAW_TRAVEL_MM = 26.7
JAW_AT_0_PCT_MM = -1.7
SLOW_S = 0.5  # baseline residual: moving average over this = pose; the rest = inertia + noise
LAG_TICKS = 6.0


def expected_contact_pct(object_mm):
    """Gripper % where the relaxed fin tips touch an object of this width."""
    return (object_mm / 2 - JAW_AT_0_PCT_MM) / JAW_TRAVEL_MM * 100


# --- recorded data ----------------------------------------------------------------


def load_csv(path):
    """CSV into a dict of numpy arrays (columns that are not all numbers stay strings)."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    out = {}
    for key in rows[0]:
        vals = [r[key] for r in rows]
        try:
            out[key] = np.array([float(v) for v in vals])
        except ValueError:
            out[key] = np.array(vals, dtype=object)
    return out


def sensor_b(rows, s):
    return np.stack([rows[f"bx{s}"], rows[f"by{s}"], rows[f"bz{s}"]], axis=1)


def stays_above(flags):
    """Index of the first element of the final all-True run, or None."""
    if not len(flags) or not flags[-1]:
        return None
    k = len(flags) - 1
    while k > 0 and flags[k - 1]:
        k -= 1
    return k


def servo_contact(rows, lag_ticks=LAG_TICKS):
    """Per step row: True where the jaw lags its command by more than free motion does.

    The free-motion lag (dead band, friction) differs by direction, so it is taken
    per trial from the rows farthest from contact: the first closing rows (also used
    for the hold at 0 %) and the last opening rows.
    """
    err = rows["pos_ticks"] - rows["cmd_ticks"]
    contact = np.zeros(len(err), dtype=bool)
    for trial in np.unique(rows["trial"]):
        in_trial = rows["trial"] == trial
        close = np.flatnonzero(in_trial & (rows["phase"] == "close"))
        opening = np.flatnonzero(in_trial & (rows["phase"] == "open"))
        for idx, ref in ((np.flatnonzero(in_trial & np.isin(rows["phase"], ["close", "hold"])), close[:3]),
                         (opening, opening[-3:])):
            if len(ref):
                contact[idx] = err[idx] - np.median(err[ref]) > lag_ticks
    return contact


def first_contact(rows, contact):
    """Per trial: row index where the servo first sees the contact that lasts to 0 %."""
    onset = {}
    for trial in np.unique(rows["trial"]):
        idx = np.flatnonzero((rows["trial"] == trial) & (rows["phase"] == "close"))
        k = stays_above(contact[idx])
        if k is not None:
            onset[trial] = idx[k]
    return onset


def contact_pos(rows, trial, k0):
    """Jaw position at first touch, between the command steps.

    Before contact the jaw follows the command (pos = cmd + free lag); after it,
    pos follows only part of each step. The two lines meet at the touch.
    """
    idx = np.flatnonzero((rows["trial"] == trial) & (rows["phase"] == "close"))
    cmd, pos = rows["cmd_ticks"][idx], rows["pos_ticks"][idx]
    n0 = int(np.flatnonzero(idx == k0)[0])
    lag = np.median(pos[:3] - cmd[:3])
    after = slice(n0, n0 + 5)
    if n0 < 1 or len(cmd[after]) < 3:
        return float(pos[n0])
    b, a = np.polyfit(cmd[after], pos[after], 1)
    if not 0 <= b < 0.95:
        return float(pos[n0])
    c = (a - lag) / (1 - b)  # command where both lines meet
    return float(np.clip(c + lag, pos[n0], pos[n0 - 1]))


# --- small numeric helpers -----------------------------------------------------------


def isotonic(x, y):
    """Least-squares non-decreasing fit of y over x (pool adjacent violators)."""
    order = np.argsort(x)
    xs, ys = x[order], y[order].astype(float)
    vals, wts, ends = [], [], []
    for i, v in enumerate(ys):
        vals.append(v)
        wts.append(1.0)
        ends.append(i)
        while len(vals) > 1 and vals[-2] > vals[-1]:
            w = wts[-2] + wts[-1]
            vals[-2] = (vals[-2] * wts[-2] + vals[-1] * wts[-1]) / w
            wts[-2] = w
            ends[-2] = ends[-1]
            vals.pop(), wts.pop(), ends.pop()
    fit = np.empty_like(ys)
    start = 0
    for v, e in zip(vals, ends):
        fit[start : e + 1] = v
        start = e + 1
    return xs, fit


def knots(x, y, n=25):
    """Monotone lookup table: isotonic fit sampled at n quantiles of x."""
    xs, fit = isotonic(x, y)
    q = np.unique(np.quantile(xs, np.linspace(0, 1, n)))
    yq = np.interp(q, xs, fit)
    return [round(float(a), 5) for a in q], [round(float(b), 4) for b in yq]


def lookup(table, x):
    xs, ys = table
    return float(np.interp(x, xs, ys)) if len(xs) else float("nan")


def unit(v):
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.where(n > 0, n, 1.0)


def moving_average(t, x, window_s):
    """Centred moving average over time (samples need not be evenly spaced)."""
    cs = np.vstack([np.zeros((1, x.shape[1])), np.cumsum(x, axis=0)])
    lo = np.searchsorted(t, t - window_s / 2)
    hi = np.searchsorted(t, t + window_s / 2, side="right")
    return (cs[hi] - cs[lo]) / (hi - lo)[:, None]


def p99(x):
    return round(float(np.quantile(x, 0.99)), 5) if len(x) else 0.0


# --- baseline ------------------------------------------------------------------------


def polarity(b_open):
    """Magnet polarity of a fin from its raw field with the gripper open.

    The fin's own magnet stack dominates the sensor's Z axis (simulation for the
    board tilted 30 deg over the stack: Bz about 7.5 of 8.3 mT). Default (+1):
    Bz > 0 with the gripper open; a stack the other way round reads Bz < 0 (-1).
    """
    m = b_open.mean(axis=0)
    notes = []
    if np.linalg.norm(m) < 1.0:
        notes.append("|B| below 1 mT with the gripper open: magnet missing or far off")
    if abs(m[2]) < 0.5 * np.linalg.norm(m):
        notes.append("Z is not the main field axis: the polarity is a guess")
    return (1 if m[2] >= 0 else -1), m, notes


def fit_baseline(pos, b, n_bins=40):
    """B0(pos) as a table of bin means."""
    edges = np.linspace(pos.min(), pos.max() + 1e-9, n_bins + 1)
    centres, means = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (pos >= lo) & (pos < hi)
        if m.sum() >= 3:
            centres.append(float(pos[m].mean()))
            means.append(b[m].mean(axis=0))
    return {"pos_ticks": [round(c, 2) for c in centres],
            "b_mT": [[round(float(v), 5) for v in m] for m in means]}


def eval_baseline(base, pos):
    xs = np.array(base["pos_ticks"])
    bs = np.array(base["b_mT"])
    pos = np.atleast_1d(pos)
    return np.stack([np.interp(pos, xs, bs[:, k]) for k in range(3)], axis=-1)


def baseline_section(hall, servo, s, open_ticks):
    """Polarity, B0(pos) and how much arm motion moves the reading, for sensor s."""
    t = hall["t"]
    pos = np.interp(t, servo["t"], servo["pos_ticks"])
    raw = sensor_b(hall, s)
    pol, b_open, notes = polarity(raw[pos >= open_ticks])
    b = pol * raw
    base = fit_baseline(pos, b)
    r = b - eval_baseline(base, pos)
    slow = moving_average(t, r, SLOW_S)
    fast = r - slow
    return {
        "polarity": pol,
        "b_open_raw_mT": [round(float(v), 4) for v in b_open],
        "polarity_notes": notes,
        "baseline": base,
        "arm_motion": {
            "p99_total_mT": p99(np.linalg.norm(r, axis=1)),
            "p99_pose_mT": p99(np.linalg.norm(slow, axis=1)),
            "p99_inertia_noise_mT": p99(np.linalg.norm(fast, axis=1)),
            "seconds": round(float(t[-1] - t[0]), 1),
        },
    }


# --- squeezes ------------------------------------------------------------------------


def squeeze_samples(rows, s, side, base, pol, contact, onset, phase="close"):
    """dB, squeeze and load of the in-contact rows of every squeeze, for one fin."""
    db_all = pol * sensor_b(rows, s) - eval_baseline(base, rows["pos_ticks"])
    out = []
    for trial, k0 in onset.items():
        idx = np.flatnonzero((rows["trial"] == trial) & (rows["phase"] == phase) & contact)
        if phase == "close":
            idx = idx[idx >= k0]
        if not len(idx):
            continue
        close = (rows["trial"] == trial) & (rows["phase"] == "close")
        free_load = np.median(rows["load"][close][:3])
        p0 = contact_pos(rows, trial, k0)
        out.append({
            "trial": int(trial),
            "placement": rows["placement"][k0],
            "kind": rows["kind"][k0],
            "location": rows[f"loc_{side}"][k0],
            "db": db_all[idx],
            "squeeze": np.maximum(p0 - rows["pos_ticks"][idx], 0) * MM_PER_TICK,
            "load": rows["load"][idx] - free_load,
        })
    return out


def fit_tables(samples):
    locs = {}
    for name in sorted({x["location"] for x in samples}):
        sel = [x for x in samples if x["location"] == name]
        db = np.concatenate([x["db"] for x in sel])
        m = np.linalg.norm(db, axis=1)
        strong = m >= np.quantile(m, 0.3)
        locs[name] = {
            "direction": [round(float(v), 5) for v in unit(db[strong].mean(axis=0))],
            "dB_to_load": knots(m, np.concatenate([x["load"] for x in sel])),
            "dB_to_squeeze_mm": knots(m, np.concatenate([x["squeeze"] for x in sel])),
            "max_dB_mT": round(float(m.max()), 4),
        }
    allm = np.concatenate([np.linalg.norm(x["db"], axis=1) for x in samples])
    pooled = {"dB_to_load": knots(allm, np.concatenate([x["load"] for x in samples]))}
    return locs, pooled


def score(section, samples, with_squeeze=True):
    """Errors of a fin's tables on samples above its contact threshold."""
    est = FinTouch(section)
    err_load, err_sq, hits, n = [], [], 0, 0
    for x in samples:
        for db, sq, ld in zip(x["db"], x["squeeze"], x["load"]):
            r = est.from_db(db)
            if not r["contact"]:
                continue
            err_load.append(r["load"] - ld)
            err_sq.append(r["squeeze_mm"] - sq)
            hits += r["location"] == x["location"]
            n += 1
    if not n:
        return None
    out = {"samples": n, "load_mae": round(float(np.mean(np.abs(err_load))), 2),
           "location_accuracy": round(hits / n, 3)}
    if with_squeeze:
        out["squeeze_mae_mm"] = round(float(np.mean(np.abs(err_sq))), 3)
    return out


def detection(rows, s, section, onset):
    """Per squeeze: when |dB| crosses the threshold, against the servo's contact."""
    db = np.linalg.norm(section["polarity"] * sensor_b(rows, s)
                        - eval_baseline(section["baseline"], rows["pos_ticks"]), axis=1)
    thr = section["contact_threshold_mT"]
    out, early, pre_rows = [], 0, 0
    for trial, k0 in onset.items():
        idx = np.flatnonzero((rows["trial"] == trial) & (rows["phase"] == "close"))
        n0 = int(np.flatnonzero(idx == k0)[0])
        pre = idx[: max(n0 - 2, 0)]
        pre_rows += len(pre)
        early += int((db[pre] > thr).sum())
        kh = stays_above(db[idx] > thr)
        d = {"trial": int(trial), "placement": rows["placement"][k0],
             "contact_pct": round(float(rows["cmd_pct"][k0]), 1)}
        if kh is None:
            d["missed"] = True
        else:
            k = idx[kh]
            d.update(steps_after_servo=kh - n0,
                     squeeze_mm=round(float(max(contact_pos(rows, trial, k0) - rows["pos_ticks"][k], 0)
                                            * MM_PER_TICK), 3),
                     load=round(float(rows["load"][k] - np.median(rows["load"][idx[:3]])), 1))
        out.append(d)
    return out, f"{early} of {pre_rows}"


# --- whole calibration -----------------------------------------------------------------


def fit_run(run, margin=1.5, stall_force_n=None):
    with open(os.path.join(run, "meta.json")) as f:
        meta = json.load(f)
    hall = load_csv(os.path.join(run, "baseline_hall.csv"))
    servo = load_csv(os.path.join(run, "baseline_servo.csv"))
    rows = load_csv(os.path.join(run, "steps.csv"))
    contact = servo_contact(rows)
    onset = first_contact(rows, contact)
    g = meta["gripper"]
    open_ticks = g["range_min"] + 0.8 * (g["range_max"] - g["range_min"])

    cal = {"format": FORMAT, "created": datetime.datetime.now().isoformat(timespec="seconds"),
           "run": os.path.abspath(run), "gripper": g,
           "object_mm": meta.get("object_mm"), "mm_per_tick": round(MM_PER_TICK, 6),
           "units": {"load": "servo Present_Load above free motion, 0.1 % of max torque",
                     "B": "mT, raw sensor axes multiplied by the fin's polarity"},
           "fins": {}}
    stall = [np.median(rows["load"][(rows["trial"] == t) & (rows["phase"] == "hold")])
             - np.median(rows["load"][(rows["trial"] == t) & (rows["phase"] == "close")][:3])
             for t in onset]
    if stall_force_n and stall:
        cal["newton_per_load"] = round(stall_force_n / float(np.median(stall)), 6)
        cal["units"]["force_n"] = ("linear scale: the stall force you measured / median stall load "
                                   "of the squeezes (assumes force proportional to load)")

    for sensor in meta["sensors"]:
        s, side = sensor["index"], sensor.get("side")
        if side is None:
            continue
        sec = {"bus": sensor["bus"], "addr": sensor.get("addr"),
               **baseline_section(hall, servo, s, open_ticks)}
        sec["contact_threshold_mT"] = round(margin * sec["arm_motion"]["p99_total_mT"], 5)
        sec["margin"] = margin
        cal["fins"][side] = sec
        samples = squeeze_samples(rows, s, side, sec["baseline"], sec["polarity"], contact, onset)
        straight = [x for x in samples if x["kind"] == "straight"]
        diagonal = [x for x in samples if x["kind"] == "diagonal"]
        if not straight:
            sec["error"] = "no straight squeeze reached contact"
            continue
        locs, pooled = fit_tables(straight)
        order = [k for k in meta["points"] if k in locs] + [k for k in locs if k not in meta["points"]]
        sec["locations"] = {k: {**locs[k], "mm_from_tip": meta["points"].get(k)} for k in order}
        sec["pooled"] = pooled
        if cal.get("newton_per_load"):
            sec["newton_per_load"] = cal["newton_per_load"]
        det, early = detection(rows, s, sec, onset)
        rep = {"contact_detection": det, "rows_above_threshold_before_contact": early,
               "straight (fitted)": score(sec, straight)}
        opening = [x for x in squeeze_samples(rows, s, side, sec["baseline"], sec["polarity"],
                                              contact, onset, phase="open") if x["kind"] == "straight"]
        if opening:
            rep["straight, opening (hysteresis)"] = score(sec, opening)
        if diagonal:
            # The jaws travel together, so the squeeze of each fin is not known in a diagonal.
            rep["diagonal (not fitted)"] = score(sec, diagonal, with_squeeze=False)
        sec["report"] = rep

    fins = [f for f in cal["fins"].values() if "locations" in f]
    if len(fins) == 2:
        a, b = fins
        cal["fins_agree"] = {
            loc: round(float(np.dot(a["locations"][loc]["direction"], b["locations"][loc]["direction"])), 3)
            for loc in a["locations"] if loc in b["locations"]}
    return cal


# --- runtime -------------------------------------------------------------------------


class FinTouch:
    """Apply one fin's section of a calibration to live readings of its sensor."""

    def __init__(self, section):
        self.sec = section
        self.pol = section["polarity"]
        self.threshold = section["contact_threshold_mT"]
        self.names = list(section["locations"])
        self.dirs = np.array([section["locations"][n]["direction"] for n in self.names])
        self.k_newton = section.get("newton_per_load")

    def from_db(self, db):
        m = float(np.linalg.norm(db))
        out = {"dB_mT": m, "contact": m > self.threshold, "location": None,
               "load": 0.0, "squeeze_mm": 0.0}
        if not out["contact"]:
            return out
        cos = self.dirs @ (np.asarray(db) / m)
        best = int(np.argmax(cos))
        loc = self.sec["locations"][self.names[best]]
        out.update(location=self.names[best], location_cos=float(cos[best]),
                   load=lookup(loc["dB_to_load"], m),
                   squeeze_mm=lookup(loc["dB_to_squeeze_mm"], m),
                   load_pooled=lookup(self.sec["pooled"]["dB_to_load"], m))
        if self.k_newton:
            out["force_n"] = out["load"] * self.k_newton
        return out

    def update(self, b_raw_mT, pos_ticks):
        """b_raw_mT: (3,) field as the sensor streams it; pos_ticks: gripper Present_Position."""
        b = self.pol * np.asarray(b_raw_mT, dtype=float)
        return self.from_db(b - eval_baseline(self.sec["baseline"], pos_ticks)[0])


def load_calibration(path):
    """({side: FinTouch} for every fin with a usable section, raw dict)."""
    with open(path) as f:
        cal = json.load(f)
    if cal.get("format") != FORMAT:
        raise ValueError(f"{path}: not a {FORMAT} file")
    return {side: FinTouch(sec) for side, sec in cal["fins"].items() if "locations" in sec}, cal
