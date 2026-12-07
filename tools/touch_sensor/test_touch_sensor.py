"""Offline tests: servo packets and the record -> fit -> estimate chain on a made-up plant.

The plant's numbers (field, stiffness, noise) are invented to exercise the code,
not a model of the real fin.  Run: python -m pytest tools/touch_sensor
"""

import argparse
import types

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


# --- made-up plant -----------------------------------------------------------------------

LO, HI = 1279, 2780
DIRS = {"tip": np.array([0.2, 0.9, 0.3]), "mid": np.array([0.8, 0.2, 0.5]),
        "root": np.array([0.3, -0.4, 0.9])}
GAIN = {"tip": 0.004, "mid": 0.010, "root": 0.020}  # mT per tick of squeeze
OBJ_PCT = 40.0  # object width as a gripper opening


class Plant:
    def __init__(self, rng):
        self.rng = rng
        self.cmd = HI
        self.location = None  # None = free sweep: the fins meet at 1 %

    def contact_tick(self):
        return LO + (OBJ_PCT if self.location else 1.0) / 100 * (HI - LO)

    def squeeze(self):
        c = self.contact_tick()
        return max(c - self.cmd, 0.0) * 0.25  # the jaw follows a quarter of the command

    def pos(self):
        return max(self.cmd, self.contact_tick() - self.squeeze()) + 1.0

    def load(self):
        return min(int(30 + 2.0 * (self.pos() - self.cmd)), 500)

    def field(self, n):
        pos = self.pos()
        base = np.array([5.0, -12.0, 3.0]) + 0.0004 * (HI - pos) * np.array([1.0, 0.5, -0.2])
        if self.location:
            d = DIRS[self.location] / np.linalg.norm(DIRS[self.location])
            base = base + d * GAIN[self.location] * self.squeeze()
        return base + self.rng.normal(0, 0.004, (n, 3))


class FakeGripper:
    def __init__(self, plant):
        self.plant, self.id, self.lo, self.hi = plant, 6, LO, HI

    def ticks(self, pct):
        return round(LO + pct / 100 * (HI - LO))

    def pct(self, ticks):
        return (ticks - LO) / (HI - LO) * 100

    def command(self, pct):
        self.plant.cmd = self.ticks(pct)

    def ramp(self, pct, seconds=1.0):
        self.command(pct)

    def release_arm(self, keep_gripper=True):
        pass

    def hold_arm(self):
        pass

    def state(self):
        p = self.plant
        return {"pos_ticks": round(p.pos()), "load": p.load(), "current_ma": 0.0,
                "servo_temp": 30, "servo_err": 0}


class FakeHall:
    n_sensors = 1

    def __init__(self, plant):
        self.plant = plant

    def since(self, t0):
        b = self.plant.field(10)[:, None, :]
        return np.zeros(10), b, np.full((10, 1), 30.0)


@pytest.fixture(scope="module")
def recording(tmp_path_factory):
    rng = np.random.default_rng(1)
    plant = Plant(rng)
    a = argparse.Namespace(dwell=1e-4, open_pct=100.0, step_pct=1.0, hold_s=1e-3)
    rec = calibrate.Recorder(a, FakeGripper(plant), FakeHall(plant))
    blank = {"location": "", "mm_from_tip": "", "object": ""}
    for r in (1, 2):
        plant.location = None
        rec.sweep({"kind": "free", **blank, "repeat": r})
    rec.pose({"kind": "pose", **blank, "repeat": 1}, seconds=5e-3)
    for r in (1, 2, 3):
        for loc, mm in (("tip", 10), ("mid", 30), ("root", 50)):
            plant.location = loc
            rec.sweep({"kind": "object", "location": loc, "mm_from_tip": mm, "object": "rod", "repeat": r})
    path = tmp_path_factory.mktemp("run") / "steps.csv"
    rec.save(path)
    meta = {"sensors": [{"index": 0, "bus": "D4D5"}], "locations": {"tip": 10, "mid": 30, "root": 50}}
    return model.load_rows(path), meta


def test_fit_recovers_plant(recording):
    rows, meta = recording
    cal = model.fit(rows, meta, 0)
    rep = cal["report"]
    # noise is 4 uT per axis averaged over 10 samples: the threshold sits well below 0.05 mT
    assert 0.001 < cal["contact_threshold_mT"] < 0.05
    for loc, d in DIRS.items():
        cos = np.dot(cal["locations"][loc]["direction"], d / np.linalg.norm(d))
        assert cos > 0.99
    assert all(not d.get("missed") for d in rep["contact_detection"])
    assert all(abs(d["steps_after_servo_contact"]) <= 3 for d in rep["contact_detection"])
    assert rep["fit_on_closing"]["location_accuracy"] > 0.95
    for cv in rep["leave_one_repeat_out"]:
        assert cv["location_accuracy"] > 0.9
        assert cv["squeeze_mae_mm"] < 0.1


def test_estimator_on_new_reading(recording):
    rows, meta = recording
    cal = model.fit(rows, meta, 0)
    est = model.FinTouch(cal)
    plant = Plant(np.random.default_rng(7))
    plant.location = "mid"
    plant.cmd = LO + 0.2 * (HI - LO)
    r = est.update(plant.field(10).mean(axis=0), plant.pos())
    assert r["contact"] and r["location"] == "mid"
    assert r["squeeze_mm"] == pytest.approx(plant.squeeze() * model.MM_PER_TICK, abs=0.05)
    plant.location = None
    plant.cmd = LO + 0.6 * (HI - LO)
    assert not est.update(plant.field(10).mean(axis=0), plant.pos())["contact"]


def test_isotonic_is_monotone():
    x = np.arange(50.0)
    y = x + np.random.default_rng(0).normal(0, 5, 50)
    xs, fit = model.isotonic(x, y)
    assert np.all(np.diff(fit) >= -1e-12)
    assert abs(fit.mean() - y.mean()) < 1e-9
