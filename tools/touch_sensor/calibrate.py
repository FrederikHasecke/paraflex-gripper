#!/usr/bin/env python3
"""Calibrate the ParaFlex Hall-sensor fins against squeeze sweeps on the real gripper.

    check   show the sensors and the gripper servo
    record  run the calibration sequence and save every step to <out>/steps.csv
    fit     turn a recording into one calibration file per sensor
    live    print contact, location and load from a calibration file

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
        for name, m in self.cal.items():
            self.bus.hold(m["id"])

    def release_arm(self, keep_gripper=True):
        for name, m in self.cal.items():
            if not (keep_gripper and m["id"] == self.id):
                self.bus.release(m["id"])

    def command(self, pct):
        self.bus.write(self.id, feetech.GOAL_POSITION, self.ticks(pct))

    def ramp(self, pct, seconds=1.0):
        start = self.pct(self.bus.position(self.id))
        for p in np.linspace(start, pct, max(int(seconds / 0.02), 2)):
            self.command(p)
            time.sleep(0.02)

    def state(self):
        b, i = self.bus, self.id
        pos, load, cur, temp = b.position(i), b.load(i), b.current_ma(i), b.read(i, feetech.PRESENT_TEMPERATURE)
        return {"pos_ticks": pos, "load": load, "current_ma": round(cur, 1), "servo_temp": temp,
                "servo_err": b.last_error}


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
        for k, v in zip(model.SENSOR_FIELDS, [*m, *sd, t]):
            row[f"{k}{s}"] = round(float(v), 5)
    return row


class Recorder:
    def __init__(self, args, gripper, hall):
        self.a, self.g, self.hall = args, gripper, hall
        self.n = hall.n_sensors
        self.rows = []
        self.trial = 0

    def step(self, base, phase, step, cmd_pct):
        t_cmd = time.monotonic()
        self.g.command(cmd_pct)
        time.sleep(self.a.dwell)
        # Average only the second half of the dwell, after the jaw has settled.
        row = {**base, "trial": self.trial, "phase": phase, "step": step,
               "t": round(time.monotonic(), 3),
               "cmd_pct": round(cmd_pct, 2), "cmd_ticks": self.g.ticks(cmd_pct),
               **sample(self.hall, self.n, t_cmd + self.a.dwell / 2), **self.g.state()}
        self.rows.append(row)
        return row

    def sweep(self, base):
        """Open -> 0 % in steps, hold at stall, then back open."""
        a = self.a
        self.trial += 1
        self.g.ramp(a.open_pct)
        time.sleep(0.5)
        closing = np.arange(a.open_pct, -1e-9, -a.step_pct)
        for i, p in enumerate(closing):
            r = self.step(base, "close", i, float(p))
            print(f"\r  close {p:5.1f} %  load {r['load']:5d}", end="", flush=True)
        for i in range(int(a.hold_s / a.dwell)):
            self.step(base, "hold", i, 0.0)
        for i, p in enumerate(closing[::-1]):
            r = self.step(base, "open", i, float(p))
            print(f"\r  open  {p:5.1f} %  load {r['load']:5d}", end="", flush=True)
        print()

    def pose(self, base, seconds):
        self.trial += 1
        self.g.ramp(self.a.open_pct)
        self.g.release_arm(keep_gripper=True)
        try:
            for i in range(int(seconds / self.a.dwell)):
                self.step(base, "pose", i, self.a.open_pct)
        finally:
            self.g.hold_arm()

    def save(self, path):
        keys = list(dict.fromkeys(k for r in self.rows for k in r))
        with open(path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(self.rows)


def ask(msg):
    """Enter = go, s = skip, q = stop recording."""
    ans = input(f"\n{msg}\n  [Enter] start  [s] skip  [q] finish > ").strip().lower()
    return {"": "go", "s": "skip", "q": "quit"}.get(ans[:1], "go")


def parse_locations(text):
    out = {}
    for part in text.split(","):
        name, mm = part.split(":")
        out[name.strip()] = float(mm)
    return out


def cmd_record(a):
    os.makedirs(a.out, exist_ok=True)
    hall = HallStream(a.hall_port)
    if not hall.n_sensors:
        sys.exit(f"no sensor on {a.hall_port}: {list(hall.errors)}")
    g = Gripper(a.servo_port, a.calibration)
    settings = g.settings()
    for k, v in LEROBOT_GRIPPER.items():
        if settings[k] != v:
            print(f"warning: gripper {k} = {settings[k]}, LeRobot sets {v}. Connect once with "
                  "lerobot-teleoperate so the stall matches normal use.")
    locations = parse_locations(a.locations)
    objects = [o.strip() for o in a.objects.split(",")]
    meta = {
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "sensors": [dict(zip(("index", "bus", "addr", "version", "range_mT"), s)) for s in hall.info],
        "gripper": {"id": g.id, "range_min": g.lo, "range_max": g.hi, **settings},
        "locations": locations,
        "objects": objects,
        "args": {k: v for k, v in vars(a).items() if k != "func"},
    }
    with open(os.path.join(a.out, "meta.json"), "w") as f:
        json.dump(meta, f, indent=2)

    print("Holding the arm at its present pose. Keep it clear of the table.")
    g.hold_arm()
    rec = Recorder(a, g, hall)
    path = os.path.join(a.out, "steps.csv")
    try:
        for r in range(1, a.repeats + 1):
            if ask(f"[free {r}/{a.repeats}] Nothing between or touching the fins.") == "go":
                rec.sweep({"kind": "free", "location": "", "mm_from_tip": "", "object": "", "repeat": r})
                rec.save(path)
        if a.pose_s > 0 and ask(
            f"[pose] Joints 1-5 go limp for {a.pose_s:.0f} s: hold the arm and move the wrist "
            "through the poses you work in. Nothing touches the fins.") == "go":
            rec.pose({"kind": "pose", "location": "", "mm_from_tip": "", "object": "", "repeat": 1}, a.pose_s)
            rec.save(path)
        stop = False
        # Repeats outermost, so slow drift spreads over all locations instead of one.
        for r in range(1, a.repeats + 1):
            for obj in objects:
                for loc, mm in locations.items():
                    act = ask(f"[{obj} @ {loc}, repeat {r}/{a.repeats}] Hold the {obj} centred "
                              f"between the fins, its middle {mm:g} mm from the fin tips. "
                              "Hold it lightly: the jaws centre it.")
                    if act == "quit":
                        stop = True
                        break
                    if act == "go":
                        rec.sweep({"kind": "object", "location": loc, "mm_from_tip": mm,
                                   "object": obj, "repeat": r})
                        rec.save(path)
                if stop:
                    break
            if stop:
                break
    finally:
        g.ramp(a.open_pct)
        rec.save(path)
        hall.close()
        print(f"\nSaved {len(rec.rows)} steps to {path}. Torque stays on; the arm holds its pose.")
    if not a.no_fit:
        a.run = a.out
        cmd_fit(a)


# --- fit -----------------------------------------------------------------------------


def cmd_fit(a):
    rows = model.load_rows(os.path.join(a.run, "steps.csv"))
    with open(os.path.join(a.run, "meta.json")) as f:
        meta = json.load(f)
    n = len(meta["sensors"])
    for s in range(n):
        name = meta["sensors"][s]["bus"]
        try:
            cal = model.fit(rows, meta, s, margin=a.margin, stall_force_n=a.stall_force_n)
        except ValueError as e:
            print(f"sensor {s} ({name}): {e}")
            continue
        out = os.path.join(a.run, f"fin_touch_{name}.json")
        with open(out, "w") as f:
            json.dump(cal, f, indent=1)
        print_report(name, cal)
        print(f"  -> {out}")
        if a.plot:
            plot(rows, s, cal, os.path.join(a.run, f"fin_touch_{name}.png"))


def print_report(name, cal):
    rep = cal["report"]
    print(f"\n== sensor {name} ==")
    print(f"contact threshold {cal['contact_threshold_mT']:.4f} mT "
          f"(noise p99 free {cal['noise']['p99_free_mT']:.4f}, pose {cal['noise']['p99_pose_mT']:.4f})")
    for loc, v in cal["locations"].items():
        print(f"  {loc:>6} @ {v['mm_from_tip']} mm: max |dB| {v['max_dB_mT']:.3f} mT, "
              f"direction {v['direction']}")
    print(f"rows above threshold before servo contact: {rep['rows_above_threshold_before_contact']}")
    for d in rep["contact_detection"]:
        if d.get("missed"):
            print(f"  trial {d['trial']:3d} {d['location']:>6}: not detected")
        else:
            print(f"  trial {d['trial']:3d} {d['location']:>6}: detected {d['steps_after_servo_contact']:+d} "
                  f"steps vs servo, squeeze {d['squeeze_mm']:.2f} mm, load {d['load']:.0f}")
    for key in ("fit_on_closing", "fit_on_opening (hysteresis)"):
        if rep.get(key):
            print(f"{key}: {rep[key]}")
    for cv in rep.get("leave_one_repeat_out", []):
        print(f"  held-out repeat {cv['held_out_repeat']}: load MAE {cv['load_mae']}, squeeze MAE "
              f"{cv['squeeze_mae_mm']} mm, location {cv['location_accuracy']:.0%}")


def plot(rows, s, cal, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  (pip install matplotlib for --plot)")
        return
    contact = model.servo_contact(rows)
    onset = model.first_contact(rows, contact)
    samples = model._object_samples(rows, s, cal["baseline"], contact, onset)
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
    b = model.sensor_b(rows, s)
    free = rows["kind"] == "free"
    for k, lab in enumerate("xyz"):
        ax[0].plot(rows["pos_ticks"][free], b[free, k], ".", ms=2, label=f"B{lab}")
        base = np.array(cal["baseline"]["b_mT"])[:, k]
        ax[0].plot(cal["baseline"]["pos_ticks"], base, "k-", lw=1)
    ax[0].set(xlabel="gripper position (ticks)", ylabel="B (mT)", title="free sweeps and B0(pos)")
    ax[0].legend()
    for loc in cal["locations"]:
        sel = [x for x in samples if x["location"] == loc]
        m = np.concatenate([np.linalg.norm(x["db"], axis=1) for x in sel])
        (dots,) = ax[1].plot(m, np.concatenate([x["load"] for x in sel]), ".", ms=3, label=loc)
        ax[2].plot(m, np.concatenate([x["squeeze"] for x in sel]), ".", ms=3, color=dots.get_color(), label=loc)
        t = cal["locations"][loc]
        ax[1].plot(*t["dB_to_load"], "-", lw=1, color=dots.get_color())
        ax[2].plot(*t["dB_to_squeeze_mm"], "-", lw=1, color=dots.get_color())
    for x in ax[1:]:
        x.axvline(cal["contact_threshold_mT"], color="grey", ls=":")
        x.set_xlabel("|dB| (mT)")
        x.legend()
    ax[1].set(ylabel="servo load above free (0.1 %)", title="closing, in contact")
    ax[2].set(ylabel="squeeze per jaw (mm)")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"  -> {path}")


# --- check / live ----------------------------------------------------------------------


def cmd_check(a):
    hall = HallStream(a.hall_port)
    print("sensors:", hall.info or "none", *hall.errors, sep="\n  ")
    time.sleep(2.0)
    t, b, temp = hall.since(time.monotonic() - 1.5)
    print(f"{len(t)} samples in 1.5 s")
    for s, info in enumerate(hall.info):
        rng = info[4]
        mean, sd = b[:, s].mean(axis=0), b[:, s].std(axis=0)
        mag = np.linalg.norm(mean)
        print(f"  {info[1]}: B = {np.round(mean, 3)} mT, |B| {mag:.2f} mT, noise {np.round(sd, 4)} mT, "
              f"{temp[:, s].mean():.1f} C")
        if mag < 1.0:
            print("    |B| below 1 mT: magnet missing, far off or this is the other fin's sensor")
        if np.abs(mean).max() > 0.9 * rng:
            print("    near the end of the range: saturation")
    hall.close()
    if a.servo_port:
        g = Gripper(a.servo_port, a.calibration)
        st = g.state()
        print(f"gripper servo {g.id}: {g.pct(st['pos_ticks']):.1f} %, {st}")
        print("settings:", g.settings())


def cmd_live(a):
    est = model.FinTouch(a.cal)
    hall = HallStream(a.hall_port)
    buses = [info[1] for info in hall.info]
    if est.cal["sensor"].get("bus") not in buses:
        sys.exit(f"sensor {est.cal['sensor']} of the calibration not in the stream: {hall.info}")
    s = buses.index(est.cal["sensor"]["bus"])
    g = Gripper(a.servo_port, a.calibration)
    try:
        while True:
            time.sleep(0.1)
            _, b, _ = hall.since(time.monotonic() - 0.1)
            if not len(b):
                continue
            pos = g.bus.position(g.id)
            r = est.update(b[:, s].mean(axis=0), pos)
            line = f"{g.pct(pos):5.1f} %  |dB| {r['dB_mT']:.3f} mT  "
            if r["contact"]:
                line += f"CONTACT {r['location']:>6}  load {r['load']:5.0f}  squeeze {r['squeeze_mm']:.2f} mm"
                if "force_n" in r:
                    line += f"  ~{r['force_n']:.1f} N"
            print(f"\r{line:<90}", end="", flush=True)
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

    sp = sub.add_parser("check", help="show sensors and servo")
    hw(sp, servo=False)
    sp.set_defaults(func=cmd_check)

    sp = sub.add_parser("record", help="run the calibration sequence")
    hw(sp)
    sp.add_argument("--out", default=f"fin_touch_{datetime.date.today():%Y%m%d}")
    sp.add_argument("--locations", default="tip:10,mid:25,root:40",
                    help="name:mm from the fin tip, comma separated")
    sp.add_argument("--objects", default="rod", help="labels of the objects, comma separated")
    sp.add_argument("--repeats", type=int, default=3)
    sp.add_argument("--open-pct", type=float, default=100.0, help="start and end of each sweep")
    sp.add_argument("--step-pct", type=float, default=1.0)
    sp.add_argument("--dwell", type=float, default=0.25, help="seconds per step")
    sp.add_argument("--hold-s", type=float, default=2.0, help="seconds at 0 %% (stall)")
    sp.add_argument("--pose-s", type=float, default=20.0, help="0 skips the arm-pose stage")
    sp.add_argument("--no-fit", action="store_true")
    sp.set_defaults(func=cmd_record)

    sp = sub.add_parser("fit", help="fit a recording")
    sp.add_argument("run", help="folder with steps.csv and meta.json")
    sp.set_defaults(func=cmd_fit)

    for sp in (sub.choices["record"], sub.choices["fit"]):
        sp.add_argument("--margin", type=float, default=1.5,
                        help="contact threshold = margin x p99 of |dB| without contact")
        sp.add_argument("--stall-force-n", type=float,
                        help="grip force you measured at 0 %% (e.g. on a kitchen scale), to add newtons")
        sp.add_argument("--plot", action="store_true", help="save a PNG per sensor (needs matplotlib)")

    sp = sub.add_parser("live", help="apply a calibration")
    hw(sp)
    sp.add_argument("cal", help="fin_touch_<bus>.json")
    sp.set_defaults(func=cmd_live)

    a = p.parse_args()
    a.func(a)


if __name__ == "__main__":
    main()
