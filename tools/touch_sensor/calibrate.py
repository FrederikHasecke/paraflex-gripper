#!/usr/bin/env -S uv run --script
# /// script
# dependencies = ["numpy", "pyserial", "matplotlib"]
# ///
"""Calibrate the ParaFlex Hall-sensor fins on the real gripper.

    check   show the sensors and the gripper servo
    record  run the calibration sequence, then fit it
    fit     fit a recording again into fin_touch.json
    live    print contact, location and load from fin_touch.json

See README.md in this folder for the sequence.
"""

import argparse
import csv
import datetime
import json
import os
import sys
import time

import numpy as np

import feetech
import model
from hall import HallStream

LEROBOT_CAL = "~/.cache/huggingface/lerobot/calibration/robots/so_follower/paraflex_follower.json"
# LeRobot's so_follower writes these to the gripper servo when it connects.
LEROBOT_GRIPPER = {"max_torque_limit": 500, "protection_current": 250, "overload_torque": 25}
SIDES_HINT = "left and right as seen from behind the gripper, camera on top"


# --- hardware --------------------------------------------------------------------------


class Gripper:
    def __init__(self, port, cal_path):
        cal_path = os.path.expanduser(cal_path)
        if not os.path.exists(cal_path):
            sys.exit(f"{cal_path} not found: pass the arm's LeRobot calibration with --calibration")
        with open(cal_path) as f:
            self.cal = json.load(f)
        g = self.cal["gripper"]
        if g.get("drive_mode", 0) != 0:
            sys.exit("gripper drive_mode 1 is not supported: 0 % must be the closed end")
        self.id, self.lo, self.hi = g["id"], g["range_min"], g["range_max"]
        self.joints = {name: m["id"] for name, m in self.cal.items() if m["id"] != self.id}
        self.bus = feetech.FeetechBus(port)

    def ticks(self, pct):
        return round(self.lo + pct / 100 * (self.hi - self.lo))

    def pct(self, ticks):
        return (ticks - self.lo) / (self.hi - self.lo) * 100

    def settings(self):
        b = self.bus
        return {
            "max_torque_limit": b.read(self.id, feetech.MAX_TORQUE_LIMIT),
            "torque_limit": b.read(self.id, feetech.TORQUE_LIMIT),
            "protection_current": b.read(self.id, feetech.PROTECTION_CURRENT),
            "overload_torque": b.read(self.id, feetech.OVERLOAD_TORQUE),
            "protection_time": b.read(self.id, feetech.PROTECTION_TIME),
        }

    def hold_arm(self):
        for i in (*self.joints.values(), self.id):
            self.bus.hold(i)

    def release_arm(self):
        """Joints 1-5 limp; the gripper keeps its torque."""
        for i in self.joints.values():
            self.bus.release(i)

    def command(self, pct):
        self.bus.write(self.id, feetech.GOAL_POSITION, self.ticks(pct))

    def ramp(self, pct, seconds=1.0):
        start = self.pct(self.bus.position(self.id))
        for p in np.linspace(start, pct, max(int(seconds / 0.02), 2)):
            self.command(p)
            time.sleep(0.02)

    def state(self):
        b, i = self.bus, self.id
        return {"pos_ticks": b.position(i), "load": b.load(i), "current_ma": round(b.current_ma(i), 1),
                "servo_temp": b.read(i, feetech.PRESENT_TEMPERATURE), "servo_err": b.last_error}

    def joint_positions(self):
        return {name: self.bus.position(i) for name, i in self.joints.items()}


# --- record --------------------------------------------------------------------------


def sample(hall, n_sensors, t0):
    """Mean and spread of the field since host time t0, per sensor."""
    _, b, temp = hall.since(t0)
    row = {"n_samples": len(b)}
    for s in range(n_sensors):
        if len(b):
            m, sd, t = b[:, s].mean(axis=0), b[:, s].std(axis=0), temp[:, s].mean()
        else:
            m = sd = np.full(3, np.nan)
            t = np.nan
        for k, v in zip(("bx", "by", "bz", "sx", "sy", "sz", "temp"), [*m, *sd, t]):
            row[f"{k}{s}"] = round(float(v), 5)
    return row


def write_csv(path, rows):
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)


def placements(points):
    """Straight squeezes at every point, then the two diagonals between the outer points."""
    names = list(points)
    tip, root = names[0], names[-1]
    out = [{"placement": n, "kind": "straight", "loc_left": n, "loc_right": n} for n in names]
    out += [{"placement": f"{root}_left_{tip}_right", "kind": "diagonal", "loc_left": root, "loc_right": tip},
            {"placement": f"{tip}_left_{root}_right", "kind": "diagonal", "loc_left": tip, "loc_right": root}]
    for p in out:
        p["mm_left"], p["mm_right"] = points[p["loc_left"]], points[p["loc_right"]]
    return out


class Recorder:
    def __init__(self, args, gripper, hall, out):
        self.a, self.g, self.hall, self.out = args, gripper, hall, out
        self.n = hall.n_sensors
        self.rows = []
        self.trial = 0

    # Which sensor sits on which fin.
    def identify(self, seconds=4.0, tries=3):
        for _ in range(tries):
            input(f"\n[fins] Press Enter, then press the LEFT fin ({SIDES_HINT}) firmly with a finger "
                  "for a second and let go.")
            t_enter = time.monotonic()
            _, ref, _ = self.hall.since(t_enter - 0.5)
            time.sleep(seconds)
            _, b, _ = self.hall.since(t_enter)
            if not len(ref) or not len(b):
                print("  no sensor data")
                continue
            change = [float(np.linalg.norm(b[:, s] - np.median(ref[:, s], axis=0), axis=1).max())
                      for s in range(self.n)]
            # robust spread: a press that started a moment early must not count as noise
            noise = [float(1.4826 * np.median(np.abs(ref[:, s] - np.median(ref[:, s], axis=0)), axis=0).max())
                     for s in range(self.n)]
            moved = [c > max(20 * nz, 0.05) for c, nz in zip(change, noise)]
            for s in range(self.n):
                print(f"  sensor {self.hall.info[s][1]}: change {change[s]:.3f} mT")
            if any(moved):
                left = int(np.argmax(change))
                return {s: ("left" if s == left else "right") for s in range(self.n)}
            if self.n == 1:
                print("  no change: the sensing fin is the right one")
                return {0: "right"}
            print("  neither sensor changed: press harder, or check the magnets")
        sys.exit("could not tell the fins apart")

    def baseline(self, seconds):
        """Arm limp and moved by the user while the gripper cycles open <-> almost closed."""
        a, g = self.a, self.g
        g.ramp(a.open_pct)
        g.release_arm()
        servo = []
        t0 = time.monotonic()
        try:
            while (t := time.monotonic() - t0) < seconds:
                tri = 1 - abs(2 * ((t / a.baseline_period) % 1) - 1)  # 0 -> 1 -> 0
                pct = a.open_pct - (a.open_pct - a.baseline_min_pct) * tri
                g.command(pct)
                servo.append({"t": round(time.monotonic(), 4), "cmd_pct": round(pct, 2),
                              **g.state(), **g.joint_positions()})
                print(f"\r  {seconds - t:4.0f} s left, gripper {pct:5.1f} %", end="", flush=True)
                time.sleep(0.02)
        finally:
            g.hold_arm()
            print()
        t, b, temp = self.hall.since(t0)
        hall_rows = [{"t": round(float(ti), 4),
                      **{f"{k}{s}": round(float(v), 5) for s in range(self.n)
                         for k, v in zip(("bx", "by", "bz", "temp"), [*b[i, s], temp[i, s]])}}
                     for i, ti in enumerate(t)]
        write_csv(os.path.join(self.out, "baseline_hall.csv"), hall_rows)
        write_csv(os.path.join(self.out, "baseline_servo.csv"), servo)
        print(f"  {len(hall_rows)} field samples, {len(servo)} servo samples "
              f"({len(hall_rows) / max(seconds, 1e-9):.0f} Hz)")
        pos = np.interp(t, [r["t"] for r in servo], [r["pos_ticks"] for r in servo])
        return {s: model.polarity(b[pos >= g.ticks(80), s]) for s in range(self.n)}

    def step(self, base, phase, step, pct, dwell):
        t_cmd = time.monotonic()
        self.g.command(pct)
        time.sleep(dwell)
        # Average only the second half of the dwell, after the jaw has settled.
        row = {**base, "trial": self.trial, "phase": phase, "step": step, "t": round(time.monotonic(), 3),
               "cmd_pct": round(pct, 2), "cmd_ticks": self.g.ticks(pct),
               **sample(self.hall, self.n, t_cmd + dwell / 2), **self.g.state()}
        self.rows.append(row)
        return row

    def squeeze(self, base):
        """Open -> stall -> hold at 0 % -> open: coarse while free, fine near and in contact.

        Once the jaw stops moving (stall), the steps down to 0 % only repeat the same
        saturated load, so the command jumps to 0 % and the opening starts back where
        the stall began.
        """
        a = self.a
        self.trial += 1
        self.g.ramp(a.open_pct)
        time.sleep(0.5)
        fine_from = model.expected_contact_pct(a.object_mm) + 10 if a.object_mm else -1
        pct, i, fine, lags, held, stall_pct = a.open_pct, 0, False, [], [], 0.0
        while True:
            r = self.step(base, "close", i, pct, a.dwell if fine else a.coarse_dwell)
            lag = r["pos_ticks"] - r["cmd_ticks"]
            if not fine:
                if len(lags) >= 3 and lag - np.median(lags) > model.LAG_TICKS:
                    fine = True
                lags.append(lag)
                fine = fine or pct <= fine_from
            print(f"\r  close {pct:5.1f} %  load {r['load']:5d}", end="", flush=True)
            if pct <= 0:
                break
            if fine and lag - np.median(lags) > model.LAG_TICKS:
                held.append(r["pos_ticks"])
                if len(held) >= a.stall_steps and held[-a.stall_steps] - held[-1] < 2:
                    stall_pct, pct = pct, 0.0
                    i += 1
                    continue
            pct = max(pct - (a.step_pct if fine else a.coarse_step_pct), 0.0)
            i += 1
        for k in range(max(int(a.hold_s / a.dwell), 1)):
            self.step(base, "hold", k, 0.0, a.dwell)
        # Open in fine steps until the jaw follows again, then a little more, then coarse.
        pct, i, free_since = max(stall_pct - a.step_pct, 0.0), 0, None
        while pct < a.open_pct:
            fine = free_since is None or pct < free_since + 5
            pct = min(pct + (a.step_pct if fine else a.coarse_step_pct), a.open_pct)
            r = self.step(base, "open", i, pct, a.dwell if fine else a.coarse_dwell)
            if free_since is None and r["pos_ticks"] - r["cmd_ticks"] - np.median(lags) < model.LAG_TICKS:
                free_since = pct
            print(f"\r  open  {pct:5.1f} %  load {r['load']:5d}", end="", flush=True)
            i += 1
        print()

    def save(self):
        if self.rows:
            write_csv(os.path.join(self.out, "steps.csv"), self.rows)


def ask(msg):
    """Enter = go, s = skip, q = stop recording."""
    ans = input(f"\n{msg}\n  [Enter] start  [s] skip  [q] finish > ").strip().lower()
    return {"": "go", "s": "skip", "q": "quit"}.get(ans[:1], "go")


def parse_points(text):
    out = {}
    for part in text.split(","):
        name, mm = part.split(":")
        out[name.strip()] = float(mm)
    return out


def describe_polarity(side, bus, pol):
    sign, b_open, notes = pol
    state = "default" if sign > 0 else "reversed: stored in the calibration, no need to turn it"
    print(f"  {side} fin ({bus}): magnet {state} (Bz {b_open[2]:+.2f} mT, |B| {np.linalg.norm(b_open):.2f} mT)")
    for n in notes:
        print(f"    {n}")


def cmd_record(a):
    os.makedirs(a.out, exist_ok=True)
    hall = HallStream(a.hall_port, keep_s=a.baseline_s + 30)
    if not hall.n_sensors:
        sys.exit(f"no sensor on {a.hall_port}: {list(hall.errors)}")
    g = Gripper(a.servo_port, a.calibration)
    settings = g.settings()
    for k, v in LEROBOT_GRIPPER.items():
        if settings[k] != v:
            print(f"warning: gripper {k} = {settings[k]}, LeRobot sets {v}. Connect once with "
                  "lerobot-teleoperate so the stall matches normal use.")
    points = parse_points(a.points)
    print("Holding the arm at its present pose; opening the gripper.")
    g.hold_arm()
    g.ramp(a.open_pct)
    rec = Recorder(a, g, hall, a.out)
    try:
        sides = rec.identify()
        meta = {
            "created": datetime.datetime.now().isoformat(timespec="seconds"),
            "sensors": [{**dict(zip(("index", "bus", "addr", "version", "range_mT"), s)), "side": sides[i]}
                        for i, s in enumerate(hall.info)],
            "gripper": {"id": g.id, "range_min": g.lo, "range_max": g.hi, **settings},
            "points": points, "object": a.object, "object_mm": a.object_mm,
            "args": {k: v for k, v in vars(a).items() if k != "func"},
        }
        with open(os.path.join(a.out, "meta.json"), "w") as f:
            json.dump(meta, f, indent=2)

        act = ask(f"[baseline] Joints 1-5 go limp for {a.baseline_s:.0f} s while the gripper opens and "
                  "closes on its own. Hold the arm away from the fins and move it around a lot: turn the "
                  "wrist, swing, stop hard. Nothing may touch the fins. (Needed: s also starts it.)")
        if act == "quit":
            sys.exit("stopped before the baseline: nothing to fit")
        pols = rec.baseline(a.baseline_s)
        for s, info in enumerate(hall.info):
            describe_polarity(sides[s], info[1], pols[s])

        for p in placements(points):
            if p["kind"] == "straight":
                where = f"between the fins, its middle {p['mm_left']:g} mm from the fin tips (mark '{p['placement']}')"
            else:
                where = (f"across the gap: on the LEFT fin at '{p['loc_left']}' ({p['mm_left']:g} mm from the tip), "
                         f"on the RIGHT fin at '{p['loc_right']}' ({p['mm_right']:g} mm)")
            act = ask(f"[{p['placement']}] Hold the {a.object} {where}. Hold it lightly: the jaws centre it.")
            if act == "quit":
                break
            if act == "go":
                rec.squeeze({**p, "object": a.object})
                rec.save()
    finally:
        g.ramp(a.open_pct)
        rec.save()
        hall.close()
        print(f"\nSaved to {a.out}. Torque stays on; the arm holds its pose.")
    a.run = a.out
    cmd_fit(a)


# --- fit -----------------------------------------------------------------------------


def cmd_fit(a):
    cal = model.fit_run(a.run, margin=a.margin, stall_force_n=a.stall_force_n)
    out = os.path.join(a.run, "fin_touch.json")
    with open(out, "w") as f:
        json.dump(cal, f, indent=1)
    for side, sec in cal["fins"].items():
        print_report(side, sec)
    if "fins_agree" in cal:
        print("\nleft/right directions agree (cos, 1 = same):", cal["fins_agree"])
    print(f"\n-> {out}")
    if a.plot:
        plot(a.run, cal, os.path.join(a.run, "fin_touch.png"))


def print_report(side, sec):
    m = sec["arm_motion"]
    print(f"\n== {side} fin ({sec['bus']}) ==")
    print(f"magnet polarity {sec['polarity']:+d}" + (" (reversed, handled)" if sec["polarity"] < 0 else ""),
          *sec["polarity_notes"], sep="\n  ")
    print(f"arm motion, p99 |dB|: total {m['p99_total_mT']:.4f} mT = pose {m['p99_pose_mT']:.4f} "
          f"+ inertia/noise {m['p99_inertia_noise_mT']:.4f}  ->  contact threshold "
          f"{sec['contact_threshold_mT']:.4f} mT")
    if "error" in sec:
        print(sec["error"])
        return
    for loc, v in sec["locations"].items():
        print(f"  {loc:>6} @ {v['mm_from_tip']} mm: max |dB| {v['max_dB_mT']:.3f} mT, direction {v['direction']}")
    rep = sec["report"]
    print(f"rows above threshold before servo contact: {rep['rows_above_threshold_before_contact']}")
    for d in rep["contact_detection"]:
        head = f"  {d['placement']:>22}: servo contact at {d['contact_pct']:5.1f} %, "
        if d.get("missed"):
            print(head + "sensor never above threshold")
        else:
            print(head + f"sensor {d['steps_after_servo']:+d} steps later, squeeze {d['squeeze_mm']:.2f} mm, "
                  f"load {d['load']:.0f}")
    for key in ("straight (fitted)", "straight, opening (hysteresis)", "diagonal (not fitted)"):
        if rep.get(key):
            print(f"{key}: {rep[key]}")


def plot(run, cal, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("(matplotlib missing: start with uv run for --plot)")
        return
    with open(os.path.join(run, "meta.json")) as f:
        meta = json.load(f)
    hall = model.load_csv(os.path.join(run, "baseline_hall.csv"))
    servo = model.load_csv(os.path.join(run, "baseline_servo.csv"))
    rows = model.load_csv(os.path.join(run, "steps.csv"))
    contact = model.servo_contact(rows)
    onset = model.first_contact(rows, contact)
    fins = [(s, sec) for s in meta["sensors"] if (sec := cal["fins"].get(s.get("side"))) and "locations" in sec]
    fig, ax = plt.subplots(len(fins), 3, figsize=(15, 4.5 * len(fins)), squeeze=False)
    for row, (sensor, sec) in zip(ax, fins):
        s, side = sensor["index"], sensor["side"]
        t = hall["t"]
        pos = np.interp(t, servo["t"], servo["pos_ticks"])
        b = sec["polarity"] * model.sensor_b(hall, s)
        r = np.linalg.norm(b - model.eval_baseline(sec["baseline"], pos), axis=1)
        row[0].plot(t - t[0], r, lw=0.6)
        row[0].axhline(sec["contact_threshold_mT"], color="grey", ls=":")
        row[0].set(xlabel="s", ylabel="|dB| (mT)", title=f"{side}: baseline, arm moving")
        samples = model.squeeze_samples(rows, s, side, sec["baseline"], sec["polarity"], contact, onset)
        for loc in sec["locations"]:
            sel = [x for x in samples if x["location"] == loc and x["kind"] == "straight"]
            m = np.concatenate([np.linalg.norm(x["db"], axis=1) for x in sel])
            (dots,) = row[1].plot(m, np.concatenate([x["load"] for x in sel]), ".", ms=3, label=loc)
            row[2].plot(m, np.concatenate([x["squeeze"] for x in sel]), ".", ms=3, color=dots.get_color(), label=loc)
            row[1].plot(*sec["locations"][loc]["dB_to_load"], "-", lw=1, color=dots.get_color())
            row[2].plot(*sec["locations"][loc]["dB_to_squeeze_mm"], "-", lw=1, color=dots.get_color())
        for x in [x for x in samples if x["kind"] == "diagonal"]:
            row[1].plot(np.linalg.norm(x["db"], axis=1), x["load"], "x", ms=3, color="k",
                        label=f"diagonal: {x['location']}")
        for x in row[1:]:
            x.axvline(sec["contact_threshold_mT"], color="grey", ls=":")
            x.set_xlabel("|dB| (mT)")
            x.legend(fontsize=7)
        row[1].set(ylabel="servo load above free (0.1 %)", title=f"{side}: closing, in contact")
        row[2].set(ylabel="squeeze per jaw (mm)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"-> {path}")


# --- check / live ----------------------------------------------------------------------


def cmd_check(a):
    hall = HallStream(a.hall_port)
    print("sensors:", hall.info or "none", *hall.errors, sep="\n  ")
    time.sleep(2.0)
    t, b, temp = hall.since(time.monotonic() - 1.5)
    print(f"{len(t)} samples in 1.5 s")
    for s, info in enumerate(hall.info):
        mean, sd = b[:, s].mean(axis=0), b[:, s].std(axis=0)
        mag = np.linalg.norm(mean)
        print(f"  {info[1]}: B = {np.round(mean, 3)} mT, |B| {mag:.2f} mT, noise {np.round(sd, 4)} mT, "
              f"{temp[:, s].mean():.1f} C")
        if mag < 1.0:
            print("    |B| below 1 mT: magnet missing or far off")
        if np.abs(mean).max() > 0.9 * info[4]:
            print("    near the end of the range: saturation")
    hall.close()
    if a.servo_port:
        g = Gripper(a.servo_port, a.calibration)
        st = g.state()
        print(f"gripper servo {g.id}: {g.pct(st['pos_ticks']):.1f} %, {st}")
        print("settings:", g.settings())


def cmd_live(a):
    fins, cal = model.load_calibration(a.cal)
    hall = HallStream(a.hall_port)
    buses = [info[1] for info in hall.info]
    index = {}
    for side in fins:
        bus = cal["fins"][side]["bus"]
        if bus not in buses:
            sys.exit(f"{side} fin's sensor {bus} not in the stream: {hall.info}")
        index[side] = buses.index(bus)
    g = Gripper(a.servo_port, a.calibration)
    try:
        while True:
            time.sleep(0.1)
            _, b, _ = hall.since(time.monotonic() - 0.1)
            if not len(b):
                continue
            pos = g.bus.position(g.id)
            line = f"{g.pct(pos):5.1f} %"
            for side, est in fins.items():
                r = est.update(b[:, index[side]].mean(axis=0), pos)
                line += f" | {side} {r['dB_mT']:.3f} mT"
                if r["contact"]:
                    line += f" {r['location']} load {r['load']:.0f}"
                    if "force_n" in r:
                        line += f" ~{r['force_n']:.1f} N"
            print(f"\r{line:<100}", end="", flush=True)
    except KeyboardInterrupt:
        print()
    finally:
        hall.close()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(required=True)

    def hw(sp, servo=True):
        sp.add_argument("--hall-port", default="/dev/ttyACM1", help="XIAO RP2040 serial port")
        sp.add_argument("--servo-port", default="/dev/ttyACM0" if servo else None,
                        help="follower arm bus port")
        sp.add_argument("--calibration", default=LEROBOT_CAL, help="LeRobot calibration JSON of the arm")

    def fit_opts(sp):
        sp.add_argument("--margin", type=float, default=1.5,
                        help="contact threshold = margin x p99 of |dB| while the arm moves")
        sp.add_argument("--stall-force-n", type=float,
                        help="grip force you measured at 0 %% (e.g. on a kitchen scale), to add newtons")
        sp.add_argument("--plot", action="store_true", help="save fin_touch.png (needs matplotlib)")

    sp = sub.add_parser("check", help="show sensors and servo")
    hw(sp, servo=False)
    sp.set_defaults(func=cmd_check)

    sp = sub.add_parser("record", help="run the calibration sequence")
    hw(sp)
    sp.add_argument("--out", default=f"fin_touch_{datetime.date.today():%Y%m%d}")
    sp.add_argument("--object", default="rod", help="what you squeeze, for the prompts and the log")
    sp.add_argument("--object-mm", type=float, help="its width; starts the fine steps before contact")
    sp.add_argument("--points", default="tip:5,upper:15,mid:30,root:45",
                    help="name:mm from the fin tip, tip first, root last")
    sp.add_argument("--open-pct", type=float, default=100.0)
    sp.add_argument("--step-pct", type=float, default=0.5, help="step near and in contact")
    sp.add_argument("--dwell", type=float, default=0.3, help="seconds per fine step")
    sp.add_argument("--coarse-step-pct", type=float, default=2.0)
    sp.add_argument("--coarse-dwell", type=float, default=0.2,
                    help="long enough for the jaw to settle: the free lag is taken from these steps")
    sp.add_argument("--hold-s", type=float, default=3.0, help="seconds at stall")
    sp.add_argument("--stall-steps", type=int, default=5,
                    help="fine steps without jaw movement that count as stall")
    sp.add_argument("--baseline-s", type=float, default=45.0)
    sp.add_argument("--baseline-min-pct", type=float, default=15.0,
                    help="the gripper cycles down to here in the baseline; the fin tips meet near 6 %%")
    sp.add_argument("--baseline-period", type=float, default=8.0, help="seconds per open-close cycle")
    fit_opts(sp)
    sp.set_defaults(func=cmd_record)

    sp = sub.add_parser("fit", help="fit a recording again")
    sp.add_argument("run", help="folder written by record")
    fit_opts(sp)
    sp.set_defaults(func=cmd_fit)

    sp = sub.add_parser("live", help="apply a calibration")
    hw(sp)
    sp.add_argument("cal", help="fin_touch.json")
    sp.set_defaults(func=cmd_live)

    a = p.parse_args()
    a.func(a)


if __name__ == "__main__":
    main()
