"""Offline tests: servo packets and the record -> fit -> estimate chain on a made-up plant.

The plant's numbers (field, stiffness, noise) are invented to exercise the code,
not a model of the real fin.  Run: uv run --with pytest --with numpy --with pyserial pytest tools/touch_sensor
"""

import argparse
import json
import time

import numpy as np
import pytest

import calibrate
import feetech
import model


class FakeSerial:
    def __init__(self, reply=b""):
        self.sent = b""
        self.reply = reply

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.sent += data

    def read(self, n):
        return self.reply[:n]


def test_read_packet_and_decode():
    bus = feetech.FeetechBus.__new__(feetech.FeetechBus)
    bus.last_error = 0
    # status: id 1, len 4, err 0x20 (overload), value 0x0402 -> load -2
    body = [1, 4, 0x20, 0x02, 0x04]
    bus.ser = FakeSerial(bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF]))
    assert bus.load(1) == -2
    assert bus.ser.sent == bytes([0xFF, 0xFF, 1, 4, 2, 60, 2, (~(1 + 4 + 2 + 60 + 2)) & 0xFF])
    assert bus.last_error == 0x20


def test_bad_checksum_raises():
    bus = feetech.FeetechBus.__new__(feetech.FeetechBus)
    bus.ser = FakeSerial(bytes([0xFF, 0xFF, 1, 4, 0, 0x10, 0x00, 0x00]))
    with pytest.raises(feetech.BusError):
        bus.position(1)


# --- made-up plant: two fins, the right magnet reversed, sensor 0 on the right ----------

LO, HI = 1279, 2780
POLARITY = {"left": 1, "right": -1}
SENSOR_SIDE = ["right", "left"]
B_OWN = np.array([0.5, -0.3, 6.0])  # canonical, gripper open
DIRS = {"tip": [0.2, 0.9, 0.3], "upper": [0.6, 0.6, 0.2], "mid": [0.8, 0.0, 0.5], "root": [0.3, -0.5, 0.8]}
DIRS = {k: np.array(v) / np.linalg.norm(v) for k, v in DIRS.items()}
GAIN = {"tip": 0.004, "upper": 0.007, "mid": 0.012, "root": 0.02}  # mT per tick of squeeze
OBJ_PCT = 40.0
RATE = 2000.0


class Plant:
    def __init__(self, rng):
        self.rng = rng
        self.cmd = HI
        self.obj = None  # placement dict while an object is held
        self.pressed = None
        self.arm_moving = False

    def contact_tick(self):
        return LO + (OBJ_PCT if self.obj else 6.0) / 100 * (HI - LO)

    def squeeze(self):
        # the jaw follows a quarter of the command until the servo's torque runs out
        return min(max(self.contact_tick() - self.cmd, 0.0) * 0.25, 60.0)

    def pos(self):
        return max(self.cmd, self.contact_tick() - self.squeeze()) + 1.0

    def load(self):
        return min(int(30 + 2.0 * (self.pos() - self.cmd)), 500)

    def field(self, side, t):
        """Raw field at the sensor of one fin."""
        other = "left" if side == "right" else "right"
        closed = 1 - (self.pos() - LO) / (HI - LO)
        b = B_OWN.copy()
        if self.obj:
            loc = self.obj[f"loc_{side}"]
            b += DIRS[loc] * GAIN[loc] * self.squeeze()
        if self.pressed == side:
            b += 0.5 * DIRS["mid"]
        b = POLARITY[side] * b + POLARITY[other] * np.array([0.05, 0.02, -0.3]) * closed
        if self.arm_moving:  # pose (slow) and fin wobble (fast)
            b += 0.05 * np.sin(2 * np.pi * t / 1.5) * np.array([1.0, 0.3, 0.1])
            b += self.rng.normal(0, 0.003, 3)
        return b + self.rng.normal(0, 0.004, 3)


class FakeGripper:
    def __init__(self, plant, hall):
        self.plant, self.hall, self.id, self.lo, self.hi = plant, hall, 6, LO, HI

    def ticks(self, pct):
        return round(LO + pct / 100 * (HI - LO))

    def pct(self, ticks):
        return (ticks - LO) / (HI - LO) * 100

    def command(self, pct):
        self.hall.since(0)  # samples up to now keep the state they were taken in
        self.plant.cmd = self.ticks(pct)

    def ramp(self, pct, seconds=1.0):
        self.command(pct)

    def release_arm(self):
        self.hall.since(0)
        self.plant.arm_moving = True

    def hold_arm(self):
        self.hall.since(0)
        self.plant.arm_moving = False

    def state(self):
        p = self.plant
        return {"pos_ticks": round(p.pos()), "load": p.load(), "current_ma": 0.0,
                "servo_temp": 30, "servo_err": 0}

    def joint_positions(self):
        return {"wrist_roll": 2048}


class FakeHall:
    """Generates samples on a fixed clock grid from the plant's present state, when asked."""

    n_sensors = 2
    info = [(0, "D4D5", "0x35", 1, 80.0), (1, "D6D7", "0x35", 1, 80.0)]

    def __init__(self, plant):
        self.plant = plant
        self.last = time.monotonic() - 1.0
        self.t, self.b = [], []

    def since(self, t0):
        """Fills the grid up to now with the present state, then returns samples after t0."""
        now = time.monotonic()
        for ti in np.arange(self.last + 1 / RATE, now, 1 / RATE):
            self.t.append(ti)
            self.b.append([self.plant.field(side, ti) for side in SENSOR_SIDE])
            self.last = ti
        t = np.array(self.t)
        k = np.searchsorted(t, t0)
        b = np.array(self.b[k:]).reshape(-1, 2, 3)
        return t[k:], b, np.full(b.shape[:2], 30.0)


ARGS = dict(open_pct=100.0, step_pct=0.5, dwell=0.004, coarse_step_pct=2.0, coarse_dwell=0.004,
            hold_s=0.02, stall_steps=5, baseline_min_pct=15.0, baseline_period=0.5, object="rod", object_mm=None)
POINTS = {"tip": 5, "upper": 15, "mid": 30, "root": 45}


def record(tmp, monkeypatch, object_mm=None):
    plant = Plant(np.random.default_rng(1))
    hall = FakeHall(plant)
    a = argparse.Namespace(**{**ARGS, "object_mm": object_mm})

    def fake_input(msg=""):
        hall.since(0)
        plant.pressed = "left"  # pressed right after Enter
        return ""

    monkeypatch.setattr(calibrate, "input", fake_input, raising=False)
    rec = calibrate.Recorder(a, FakeGripper(plant, hall), hall, str(tmp))
    sides = rec.identify(seconds=0.05)
    plant.pressed = None
    pols = rec.baseline(2.0)
    for p in calibrate.placements(POINTS):
        plant.obj = p
        rec.squeeze({**p, "object": "rod"})
    rec.save()
    meta = {"sensors": [{**dict(zip(("index", "bus", "addr", "version", "range_mT"), s)), "side": sides[i]}
                        for i, s in enumerate(hall.info)],
            "gripper": {"id": 6, "range_min": LO, "range_max": HI}, "points": POINTS, "object_mm": object_mm}
    with open(tmp / "meta.json", "w") as f:
        json.dump(meta, f)
    return sides, pols


@pytest.fixture(scope="module")
def run(tmp_path_factory):
    mp = pytest.MonkeyPatch()
    tmp = tmp_path_factory.mktemp("run")
    sides, pols = record(tmp, mp, object_mm=18.0)
    mp.undo()
    return tmp, sides, pols, model.fit_run(str(tmp))


def check_detection(sec, side):
    """The sensor fires where the plant's |dB| passes the threshold, never before contact."""
    pl = {p["placement"]: p[f"loc_{side}"] for p in calibrate.placements(POINTS)}
    for d in sec["report"]["contact_detection"]:
        assert not d.get("missed") and d["steps_after_servo"] >= -1, d
        expect = sec["contact_threshold_mT"] / GAIN[pl[d["placement"]]] * model.MM_PER_TICK
        assert d["squeeze_mm"] == pytest.approx(expect, abs=0.05), (d, expect)


def test_identify_and_polarity(run):
    _, sides, pols, cal = run
    assert sides == {0: "right", 1: "left"}
    assert pols[0][0] == -1 and pols[1][0] == 1  # as seen live after the baseline
    assert cal["fins"]["right"]["polarity"] == -1
    assert cal["fins"]["left"]["polarity"] == 1


def test_fit_recovers_plant(run):
    _, _, _, cal = run
    for loc, cos in cal["fins_agree"].items():
        assert cos > 0.99, loc  # both fins read alike once the reversed magnet is handled
    for side, sec in cal["fins"].items():
        m = sec["arm_motion"]
        assert m["p99_pose_mT"] > m["p99_inertia_noise_mT"] > 0
        assert sec["contact_threshold_mT"] > m["p99_total_mT"]
        for loc, d in DIRS.items():
            assert np.dot(sec["locations"][loc]["direction"], d) > 0.99, (side, loc)
        rep = sec["report"]
        assert rep["rows_above_threshold_before_contact"].startswith("0 of")
        check_detection(sec, side)
        assert rep["straight (fitted)"]["location_accuracy"] > 0.95
        assert rep["straight, opening (hysteresis)"]["location_accuracy"] > 0.9
        diag = rep["diagonal (not fitted)"]
        assert diag["location_accuracy"] > 0.9 and diag["load_mae"] < 15


def test_estimator_reads_raw_field(run):
    tmp, _, _, cal = run
    path = tmp / "fin_touch.json"
    with open(path, "w") as f:
        json.dump(cal, f)
    fins, _ = model.load_calibration(str(path))
    plant = Plant(np.random.default_rng(7))
    plant.obj = {"loc_left": "root", "loc_right": "tip"}
    plant.cmd = LO + 0.2 * (HI - LO)
    for side, loc in (("left", "root"), ("right", "tip")):
        b = np.mean([plant.field(side, 0) for _ in range(10)], axis=0)
        r = fins[side].update(b, plant.pos())
        assert r["contact"] and r["location"] == loc
    plant.obj = None
    plant.cmd = LO + 0.6 * (HI - LO)
    assert not fins["right"].update(plant.field("right", 0), plant.pos())["contact"]


def test_lag_only_without_object_size(tmp_path, monkeypatch):
    record(tmp_path, monkeypatch, object_mm=None)
    cal = model.fit_run(str(tmp_path))
    for side, sec in cal["fins"].items():
        check_detection(sec, side)


def test_isotonic_is_monotone():
    x = np.arange(50.0)
    y = x + np.random.default_rng(0).normal(0, 5, 50)
    xs, fit = model.isotonic(x, y)
    assert np.all(np.diff(fit) >= -1e-12)
    assert abs(fit.mean() - y.mean()) < 1e-9
