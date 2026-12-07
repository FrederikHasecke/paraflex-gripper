# Touch-sensor calibration

Each Hall-sensor ear holds a TMAG5273 over a 3 × 2 mm magnet in the fin's back
wall. When the fin bends, the magnet moves and the field at the sensor changes.
How much it changes for a given squeeze depends on the print: TPU grade,
infill, layer bonding and where the magnet ended up. This calibration measures
that for your fins, so that the field change can be read as contact, contact
location and squeeze.

Status: written and tested only against a made-up plant in
`test_touch_sensor.py`. Not yet run on a printed fin, a TMAG5273 board or the
servo. The firmware's register settings come from the TI datasheet and are not
checked on a board.

## What you need

- The touch-sensor parts from [`STL/`](../../STL/README.md): a sensor ear and a
  magnet fin per sensing fin, and `paraflex-camera_mount_xiao.stl`.
- Adafruit TMAG5273 breakout (#6490) per ear, Seeed XIAO RP2040, STEMMA QT
  cable per ear.
- One or more test objects, **not magnetic** (wood, plastic, a printed PLA
  cylinder; no steel screwdriver shafts or pliers), rigid, about 10–20 mm wide.
  A soft one (foam) as a second object is optional.
- A pen to mark the contact points on the fin's gripping face.
- Python 3 with `numpy` and `pyserial`; `matplotlib` for `--plot`.

## Wiring and firmware

Solder the STEMMA QT cable to the XIAO's edge pads: red to 3V3, black to GND,
blue (SDA) to D4, yellow (SCL) to D5. A second ear goes to the same 3V3/GND and
to D6 (SDA) and D7 (SCL), so both boards keep their default address.

Flash MicroPython for the XIAO RP2040 (micropython.org, board
`SEEED_XIAO_RP2040`: hold BOOT, plug in, copy the `.uf2`), then copy the
firmware:

```bash
pip install mpremote numpy pyserial matplotlib
```

```bash
mpremote cp tools/touch_sensor/firmware/main.py :main.py
```

It streams `D,<ms>,<Bx>,<By>,<Bz>,<temp>,...` at 100 Hz, one group per sensor.

## Check

Close LeRobot first: the script talks to the servos itself. Ports and the
LeRobot calibration file are options (`--hall-port`, `--servo-port`,
`--calibration`, see `--help`).

```bash
python tools/touch_sensor/calibrate.py check --servo-port /dev/ttyACM0
```

It lists the sensors by bus (`D4D5`, `D6D7`), the field, its noise and the
servo state. Expect a few mT on the sensor over its fin's magnet. Below 1 mT
the magnet is missing or far off; near the range end the sensor saturates.
It also warns if the gripper's torque settings differ from what LeRobot sets
(`Max_Torque_Limit` 500, `Protection_Current` 250, `Overload_Torque` 25): then
the stall during calibration would not match normal use. Connect once with
`lerobot-teleoperate` to set them.

## The sequence

```bash
python tools/touch_sensor/calibrate.py record --out fin_touch_run1 --plot
```

Before you start:

1. Put the arm in the pose you grip in, with the jaws clear of the table and
   any steel. The script holds every joint at its present position.
2. Mark the contact points on the gripping face of each sensing fin, measured
   from the tip: by default `tip` 10 mm, `mid` 25 mm and `root` 40 mm
   (`--locations tip:10,mid:25,root:40`). The fin reaches about 55 mm past
   the fin holder, so `root` stays clear of the holder and the ear. Add or
   move points with `--locations`.

The script then asks for each step and waits for Enter (`s` skips one, `q`
stops and keeps what was recorded):

1. **Free sweeps** (×`--repeats`, default 3). Nothing between the fins. The
   gripper opens to 100 %, closes in 1 % steps to 0 %, holds there 2 s and opens
   again in 1 % steps. This gives the field without contact at every jaw
   position: it changes as the jaws move because the other fin's magnet and
   the servo move relative to the sensor. At the end the fins press into each
   other; those steps are left out of the baseline.
2. **Arm poses** (20 s, `--pose-s 0` skips it). Joints 1–5 go limp: hold the
   arm and turn the wrist through the poses you work in. The Earth's field
   and steel nearby shift the reading as the sensor turns; the contact
   threshold must stay above that. The gripper stays open and holds.
3. **Squeezes** (each object × each point × `--repeats`). Hold the object
   upright between the fins with its middle on the mark, lightly: both jaws
   close by the same amount, so they centre it. The gripper runs the same
   sweep as in 1: from no contact, through first touch, to full stall at 0 %
   and back. The repeats are the outer loop, so drift over the session spreads
   over all points.

At the defaults one sweep takes about 55 s (101 steps × 0.25 s each way,
2 s hold), so 3 free sweeps and 9 squeezes take about 11 minutes. `--dwell`
and `--step-pct` trade time for resolution.

Every step is written to `<out>/steps.csv` (command, servo position, load,
current, temperature, and the field mean and spread per sensor) with the run's
settings in `meta.json`, after each sweep, so an aborted run keeps its data.

## The fit

`record` fits at the end; to fit again, for example with other options:

```bash
python tools/touch_sensor/calibrate.py fit fin_touch_run1 --plot
```

For each sensor it writes `fin_touch_<bus>.json` (and a PNG with `--plot`):

- **Contact from the servo.** The servo's position tells when the jaw stops
  following the command. This is the reference for "in contact" and for the
  squeeze: jaw travel past first touch, per jaw, at 11.60 mm per servo
  radian (jaw travel / servo travel from [`simulation/README.md`](../../simulation/README.md)).
- **Baseline** `B0(pos)`: the free-sweep field per jaw position.
  `dB = B − B0(pos)` is what bending the fin adds.
- **Contact threshold**: `--margin` (1.5) × the 99th percentile of `|dB|`
  over the free sweeps and the arm poses.
- **Per point**: the direction of `dB` (unit vector) and two monotone tables,
  `|dB|` → servo load above free motion and `|dB|` → squeeze. A live reading
  takes the point whose direction is closest and reads its tables.
- **Newtons, only if you measured them**: `--stall-force-n` with the grip
  force you measured at 0 % (for example on a kitchen scale) scales the load
  linearly. Without it the force stays in servo load units (0.1 % of the
  servo's maximum torque), which is a torque reading through the rack and
  pinion, not a force measurement.

The report shows how well this works on your fins:

| Line | Read it as |
|---|---|
| `rows above threshold before servo contact` | should be 0; otherwise noise, a magnetic object or drift |
| `detected ±n steps vs servo` | the Hall sensor sees the touch n steps after (+) or before (−) the servo |
| `fit_on_closing` | errors on the data it was fitted to |
| `fit_on_opening (hysteresis)` | the same tables applied while the gripper opens: how far the release path differs from the squeeze |
| `held-out repeat` | fitted without one repeat, tested on it: the number to trust |

If the three points' directions are nearly the same, the location guess is
not reliable and the load tables of the points will disagree; use the
`load_pooled` value instead.

## Using a calibration

```python
from model import FinTouch            # tools/touch_sensor on the path

touch = FinTouch("fin_touch_run1/fin_touch_D4D5.json")
r = touch.update(b_mT, gripper_pos_ticks)  # field of that sensor, Present_Position
# r["contact"], r["location"], r["load"], r["squeeze_mm"], r["force_n"] (with --stall-force-n)
```

`calibrate.py live <cal.json>` prints the same live, reading the gripper
position from the servo.

The baseline is tied to the arm pose range of the calibration and to the
sensor's offset at the time; re-run the sequence after re-mounting an ear,
changing a fin or if `live` shows contact with nothing touching.

## Tests

```bash
cd tools/touch_sensor && python -m pytest -q
```
