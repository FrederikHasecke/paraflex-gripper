"""Fit a per-fin touch calibration from recorded squeeze sweeps, and apply it.

Terms used throughout:
  B         field at the Hall element (mT, 3 axes)
  B0(pos)   field with nothing touching the fin, as a function of the gripper
            servo position: the other fin's magnet and the servo move with it
  dB        B - B0(pos); |dB| is what the fin's deformation adds
  squeeze   jaw travel past first contact (mm per jaw), from the servo position
  load      servo Present_Load above its free-motion value (0.1 % of max torque)
Contact "truth" comes from the servo: the jaw stops following the command.
"""

import csv
import json
import math

import numpy as np

# Jaw travel per servo radian, from simulation/README.md (26.7 mm / 2.303 rad).
PINION_RADIUS_MM = 11.60
MM_PER_TICK = PINION_RADIUS_MM * 2 * math.pi / 4096

SENSOR_FIELDS = ("bx", "by", "bz", "sx", "sy", "sz", "temp")


# --- recorded data ----------------------------------------------------------------


def load_rows(path):
    """Read steps.csv into a dict of numpy arrays (strings stay object arrays)."""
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


def servo_contact(rows, lag_ticks=6.0):
    """Per row: True where the jaw lags its command by more than free motion does.

    The lag in free motion (servo dead band, friction) differs by direction, so it
    is taken per trial from the rows farthest from contact: the first closing rows
    (also used for the hold at 0 %) and the last opening rows.
    """
    err = rows["pos_ticks"] - rows["cmd_ticks"]
    contact = np.zeros(len(err), dtype=bool)
    for trial in np.unique(rows["trial"]):
        in_trial = rows["trial"] == trial
        close = np.flatnonzero(in_trial & (rows["phase"] == "close"))
        opening = np.flatnonzero(in_trial & (rows["phase"] == "open"))
        for idx, ref in ((np.flatnonzero(in_trial & np.isin(rows["phase"], ["close", "hold"])), close[:5]),
                         (opening, opening[-5:])):
            if len(ref):
                contact[idx] = err[idx] - np.median(err[ref]) > lag_ticks
    return contact


def stays_above(flags):
    """Index of the first element of the final all-True run, or None."""
    if not len(flags) or not flags[-1]:
        return None
    k = len(flags) - 1
    while k > 0 and flags[k - 1]:
        k -= 1
    return k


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
    lag = np.median(pos[:5] - cmd[:5])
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
    if len(xs) == 0:
        return float("nan")
    return float(np.interp(x, xs, ys))


def unit(v):
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.where(n > 0, n, 1.0)


# --- fit -----------------------------------------------------------------------------


def fit_baseline(pos, b, n_bins=40):
    """B0(pos) as a table of bin means over the free, contact-free rows."""
    edges = np.linspace(pos.min(), pos.max() + 1e-9, n_bins + 1)
    centres, means = [], []
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (pos >= lo) & (pos < hi)
        if m.sum() >= 2:
            centres.append(float(pos[m].mean()))
            means.append(b[m].mean(axis=0))
    return {"pos_ticks": [round(c, 2) for c in centres],
            "b_mT": [[round(float(v), 5) for v in m] for m in means]}


def eval_baseline(base, pos):
    xs = np.array(base["pos_ticks"])
    bs = np.array(base["b_mT"])
    pos = np.atleast_1d(pos)
    return np.stack([np.interp(pos, xs, bs[:, k]) for k in range(3)], axis=-1)


def fit_location(db, squeeze, load):
    m = np.linalg.norm(db, axis=1)
    strong = m >= np.quantile(m, 0.3)
    return {
        "direction": [round(float(v), 5) for v in unit(db[strong].mean(axis=0))],
        "dB_to_load": knots(m, load),
        "dB_to_squeeze_mm": knots(m, squeeze),
        "max_dB_mT": round(float(m.max()), 4),
    }


def _object_samples(rows, s, base, contact, onset, phase="close"):
    """dB, squeeze and load for the in-contact rows of every object trial."""
    b = sensor_b(rows, s)
    db = b - eval_baseline(base, rows["pos_ticks"])
    out = []
    for trial, k0 in onset.items():
        if rows["kind"][k0] != "object":
            continue
        idx = np.flatnonzero((rows["trial"] == trial) & (rows["phase"] == phase) & contact)
        if phase == "close":
            idx = idx[idx >= k0]
        if not len(idx):
            continue
        free_load = np.median(rows["load"][(rows["trial"] == trial) & (rows["phase"] == "close")][:5])
        p0 = contact_pos(rows, trial, k0)
        out.append({
            "trial": trial,
            "location": rows["location"][k0],
            "repeat": rows["repeat"][k0],
            "db": db[idx],
            "squeeze": np.maximum(p0 - rows["pos_ticks"][idx], 0) * MM_PER_TICK,
            "load": rows["load"][idx] - free_load,
        })
    return out


def _fit_maps(samples):
    locs = {}
    for name in sorted({s["location"] for s in samples}):
        sel = [s for s in samples if s["location"] == name]
        locs[name] = fit_location(np.concatenate([s["db"] for s in sel]),
                                  np.concatenate([s["squeeze"] for s in sel]),
                                  np.concatenate([s["load"] for s in sel]))
    allm = np.concatenate([np.linalg.norm(s["db"], axis=1) for s in samples])
    pooled = {
        "dB_to_load": knots(allm, np.concatenate([s["load"] for s in samples])),
        "dB_to_squeeze_mm": knots(allm, np.concatenate([s["squeeze"] for s in samples])),
    }
    return locs, pooled


def _score(cal, samples, threshold):
    """Errors of a calibration on in-contact samples (|dB| above threshold)."""
    est = FinTouch(cal)
    err_load, err_sq, hits, n = [], [], 0, 0
    for s in samples:
        for db, sq, ld in zip(s["db"], s["squeeze"], s["load"]):
            if np.linalg.norm(db) < threshold:
                continue
            r = est.from_db(db)
            err_load.append(r["load"] - ld)
            err_sq.append(r["squeeze_mm"] - sq)
            hits += r["location"] == s["location"]
            n += 1
    if not n:
        return None
    return {
        "samples": n,
        "load_mae": round(float(np.mean(np.abs(err_load))), 2),
        "squeeze_mae_mm": round(float(np.mean(np.abs(err_sq))), 3),
        "location_accuracy": round(hits / n, 3),
    }


def fit(rows, meta, s, margin=1.5, stall_force_n=None):
    """Calibration dict for sensor index s."""
    contact = servo_contact(rows)
    onset = first_contact(rows, contact)
    b = sensor_b(rows, s)
    kind = rows["kind"]

    free = (kind == "free") & ~contact & np.isin(rows["phase"], ["close", "open"])
    if free.sum() < 20:
        raise ValueError("too few free, contact-free rows: record the free sweeps first")
    base = fit_baseline(rows["pos_ticks"][free], b[free])
    resid = np.linalg.norm(b[free] - eval_baseline(base, rows["pos_ticks"][free]), axis=1)
    p99_free = float(np.quantile(resid, 0.99))

    pose = kind == "pose"
    p99_pose = 0.0
    if pose.any():
        r = np.linalg.norm(b[pose] - eval_baseline(base, rows["pos_ticks"][pose]), axis=1)
        p99_pose = float(np.quantile(r, 0.99))
    threshold = margin * max(p99_free, p99_pose)

    samples = _object_samples(rows, s, base, contact, onset)
    if not samples:
        raise ValueError("no object trial reached contact: check the object placement")
    locs, pooled = _fit_maps(samples)

    cal = {
        "format": "paraflex-fin-touch/1",
        "sensor": meta["sensors"][s] if s < len(meta.get("sensors", [])) else {"index": s},
        "gripper": meta.get("gripper", {}),
        "mm_per_tick": round(MM_PER_TICK, 6),
        "baseline": base,
        "noise": {"p99_free_mT": round(p99_free, 5), "p99_pose_mT": round(p99_pose, 5),
                  "margin": margin},
        "contact_threshold_mT": round(threshold, 5),
        "locations": {k: {**v, "mm_from_tip": meta.get("locations", {}).get(k)} for k, v in locs.items()},
        "pooled": pooled,
        "units": {"load": "servo Present_Load above free motion, 0.1 % of max torque"},
    }

    if stall_force_n:
        hold = [np.median(rows["load"][(rows["trial"] == t) & (rows["phase"] == "hold")])
                - np.median(rows["load"][(rows["trial"] == t) & (rows["phase"] == "close")][:5])
                for t, k in onset.items() if kind[k] == "object"]
        cal["newton_per_load"] = round(stall_force_n / float(np.median(hold)), 6)
        cal["units"]["force_n"] = ("linear scale: the stall force you measured / median stall "
                                   "load of the object trials (assumes force proportional to load)")

    cal["report"] = report(rows, s, cal, contact, onset, samples)
    return cal


def report(rows, s, cal, contact, onset, samples):
    """Detection lag, hysteresis and leave-one-repeat-out errors."""
    base, thr = cal["baseline"], cal["contact_threshold_mT"]
    db = np.linalg.norm(sensor_b(rows, s) - eval_baseline(base, rows["pos_ticks"]), axis=1)
    detect = []
    early = 0
    pre_rows = 0
    for trial, k0 in onset.items():
        if rows["kind"][k0] != "object":
            continue
        idx = np.flatnonzero((rows["trial"] == trial) & (rows["phase"] == "close"))
        n0 = int(np.flatnonzero(idx == k0)[0])
        kh = stays_above(db[idx] > thr)
        # Rows above threshold well before the servo sees contact: noise, a magnetic
        # object or a drifting offset rather than the fin bending.
        pre = idx[: max(n0 - 3, 0)]
        pre_rows += len(pre)
        early += int((db[pre] > thr).sum())
        if kh is None:
            detect.append({"trial": int(trial), "location": rows["location"][k0], "missed": True})
            continue
        k = idx[kh]
        free_load = np.median(rows["load"][idx[:5]])
        detect.append({
            "trial": int(trial),
            "location": rows["location"][k0],
            "steps_after_servo_contact": kh - n0,
            "squeeze_mm": round(float(max(contact_pos(rows, trial, k0) - rows["pos_ticks"][k], 0) * MM_PER_TICK), 3),
            "load": round(float(rows["load"][k] - free_load), 1),
        })

    out = {
        "contact_detection": detect,
        "rows_above_threshold_before_contact": f"{early} of {pre_rows}",
        "fit_on_closing": _score(cal, samples, thr),
    }
    opening = _object_samples(rows, s, base, contact, onset, phase="open")
    if opening:
        out["fit_on_opening (hysteresis)"] = _score(cal, opening, thr)

    repeats = sorted({x["repeat"] for x in samples})
    if len(repeats) > 1:
        cv = []
        for r in repeats:
            train = [x for x in samples if x["repeat"] != r]
            test = [x for x in samples if x["repeat"] == r]
            if not train or not test:
                continue
            locs, pooled = _fit_maps(train)
            sc = _score({**cal, "locations": locs, "pooled": pooled}, test, thr)
            if sc:
                cv.append({"held_out_repeat": int(r), **sc})
        out["leave_one_repeat_out"] = cv
    return out


# --- runtime -------------------------------------------------------------------------


class FinTouch:
    """Apply a calibration to live readings of one sensor."""

    def __init__(self, cal):
        if isinstance(cal, str):
            with open(cal) as f:
                cal = json.load(f)
        self.cal = cal
        self.threshold = cal["contact_threshold_mT"]
        self.names = list(cal["locations"])
        self.dirs = np.array([cal["locations"][n]["direction"] for n in self.names])
        self.k_newton = cal.get("newton_per_load")

    def from_db(self, db):
        m = float(np.linalg.norm(db))
        out = {"dB_mT": m, "contact": m > self.threshold, "location": None,
               "load": 0.0, "squeeze_mm": 0.0}
        if not out["contact"]:
            return out
        cos = self.dirs @ (np.asarray(db) / m)
        best = int(np.argmax(cos))
        loc = self.cal["locations"][self.names[best]]
        out.update(location=self.names[best], location_cos=float(cos[best]),
                   load=lookup(loc["dB_to_load"], m),
                   squeeze_mm=lookup(loc["dB_to_squeeze_mm"], m),
                   load_pooled=lookup(self.cal["pooled"]["dB_to_load"], m))
        if self.k_newton:
            out["force_n"] = out["load"] * self.k_newton
        return out

    def update(self, b_mT, pos_ticks):
        """b_mT: (3,) field of this sensor; pos_ticks: gripper Present_Position."""
        db = np.asarray(b_mT, dtype=float) - eval_baseline(self.cal["baseline"], pos_ticks)[0]
        return self.from_db(db)
