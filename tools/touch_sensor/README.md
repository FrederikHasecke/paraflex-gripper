# Touch-sensor calibration

Each Hall-sensor ear holds a TMAG5273 board, tilted 30° over the root of the
fin's back. The fin carries a stack of four 3 × 2 mm magnets in a pocket along
the fin under the board. When the fin bends, the stack moves and tilts and the
field at the sensor changes. How much it changes for a given squeeze depends
on the print: TPU grade, infill, layer bonding and how the stack sits in its
pocket. This calibration measures
that for your fins, so that the field change can be read as contact, contact
location and squeeze.

Status: written and tested only against a made-up plant in
`test_touch_sensor.py`. Not yet run on a printed fin, a TMAG5273 board or the
servo. The firmware's register settings come from the TI datasheet and are not
checked on a board.

## What you need

- The touch-sensor parts from [`STL/`](../../STL/README.md): per sensing fin a
  sensor ear (`paraflex-sensor_ear.stl`) and a magnet fin
  (`soft_fin-rnew.stl`), and `paraflex-camera_mount_xiao.stl`.
- Four 3 × 2 mm N52 disc magnets per sensing fin, and CA glue. Stack them,
  push the stack in through the channel at the fin's root until it stops,
  and glue it: the four discs must act as one rigid piece. A stack that
  shifts or bends in its pocket from one squeeze to the next breaks the
  calibration (simulation: position error about three times larger).
- Adafruit TMAG5273 breakout (#6490) per ear, Seeed XIAO RP2040, STEMMA QT
  cable per ear.
- Brass, stainless A2/A4 or nylon screws near the sensor and the magnets.
  Plain or hardened steel can stay magnetised and shift the sensor's offset.
- One obstacle of known width, **not magnetic** (wood, plastic, a printed PLA
  cylinder; no steel screwdriver shafts or pliers), rigid, about 15–25 mm wide.
- A pen to mark the contact points on the fin's gripping face.
- Python 3 and [uv](https://docs.astral.sh/uv/). `calibrate.py` declares its
  packages (`numpy`, `pyserial`, `matplotlib`) inline, so `uv run` installs them.

## Wiring and firmware

Solder the STEMMA QT cable to the XIAO's edge pads: red to 3V3, black to GND,
blue (SDA) to D4, yellow (SCL) to D5. A second ear goes to the same 3V3/GND and
to D6 (SDA) and D7 (SCL), so both boards keep their default address.

<img src="https://files.seeedstudio.com/wiki/XIAO-RP2040/img/XIAO_RP2040_front_pinout.png" alt="Seeed XIAO RP2040 front pinout" width="600">

XIAO RP2040 pinout, front side (image: Seeed Studio wiki).

Flash MicroPython for the XIAO RP2040
([micropython.org/download/SEEED_XIAO_RP2040](https://micropython.org/download/SEEED_XIAO_RP2040/):
hold BOOT, plug in, copy the `.uf2`), then copy the
firmware with [uv](https://docs.astral.sh/uv/):

```bash
uvx mpremote cp tools/touch_sensor/firmware/main.py :main.py
```

It streams `D,<ms>,<Bx>,<By>,<Bz>,<temp>,...` at 100 Hz, one group per sensor.

## Check

Close LeRobot first: the script talks to the servos itself. Ports and the
LeRobot calibration file are options (`--hall-port`, `--servo-port`,
`--calibration`, see `--help`).

```bash
uv run tools/touch_sensor/calibrate.py check --servo-port /dev/ttyACM0
```

It lists the sensors by bus (`D4D5`, `D6D7`), the field, its noise and the
servo state. Expect roughly 8 mT on the sensor with the gripper open, most
of it on the sensor's Z axis (simulation of the four-disc stack, N52
remanence from the datasheet class, not measured: |B| 8.3 mT, Bz about 7.5 mT;
up to about 12 mT on one axis at 9 N). Below 1 mT the magnet is missing or far
off; near the range end the sensor saturates.
It also warns if the gripper's torque settings differ from what LeRobot sets
(`Max_Torque_Limit` 500, `Protection_Current` 250, `Overload_Torque` 25): then
the stall during calibration would not match normal use. Connect once with
`lerobot-teleoperate` to set them.

## The sequence

```bash
uv run tools/touch_sensor/calibrate.py record --object-mm 18 --out fin_touch_run1 --plot
```

Before you start:

1. Put the arm in a pose with the jaws clear of the table and any steel. The
   script holds every joint at its present position and opens the gripper.
2. Mark the points on the gripping face of each fin, measured from the tip:
   by default `tip` 5, `upper` 15, `mid` 30 and `root` 45 mm
   (`--points tip:5,upper:15,mid:30,root:45`, tip first, root last). The fin
   reaches about 55 mm past the fin holder (Blender scene), so `root` sits
   about 10 mm in front of the holder.
3. Have one obstacle ready: rigid, not magnetic, about 15–25 mm wide. Pass its
   width with `--object-mm`: the gripper then slows down before it reaches it.
   Without it the gripper slows down only once the servo feels the contact.

Each stage waits for Enter (`s` skips a placement, `q` stops and keeps what
was recorded). Left and right are as seen from behind the gripper, camera on
top.

1. **Which fin is which.** Press Enter, then press the left fin with a finger
   and let go. The sensor that moves is the left fin's. With one ear and no
   change, the sensing fin is the right one.
2. **Baseline, arm moving** (`--baseline-s`, 45 s). Joints 1–5 go limp and the
   gripper opens and closes on its own between 100 % and 15 %
   (`--baseline-min-pct`; the fin tips meet near 6 %). Hold the arm away from
   the fins and move it around a lot: turn the wrist, swing it, stop hard.
   Nothing may touch the fins. This records, at 100 Hz:
   - the field with no contact at every jaw position (the other fin's magnet
     moves with the jaws and the servo's magnets turn with them; ESTIMATE from
     a field model with assumed servo internals: up to about 0.1 mT over the
     last 10 mm of closing, about what a 0.5 N touch gives),
   - how much the arm pose moves the reading (the Earth's field, steel
     nearby; the part slower than 0.5 s),
   - how much the fins' own inertia and the sensor noise move it (the rest),
   - which way round each fin's magnet is (below).
3. **Squeezes.** For each placement, hold the obstacle lightly where asked:
   the jaws close by the same amount, so they centre it.
   - Straight: the obstacle's middle on the same mark on both fins, for
     `tip`, `upper`, `mid` and `root`.
   - Diagonal: across the gap, on the left fin at `root` and the right fin at
     `tip`, then the other way round.

   The gripper closes from 100 % in 2 % steps, then in 0.5 % steps
   (`--step-pct`) with 0.3 s each (`--dwell`) from shortly before contact,
   until the jaw stops moving (stall). It then goes to 0 %, holds there 3 s
   (`--hold-s`), and opens in 0.5 % steps from the stall point until the jaw
   follows again, then in 2 % steps.

You do not need to tell the script when contact starts or ends: it reads that
from the servo afterwards. The Enter presses only tell it which placement
comes next.

The run writes `<out>/meta.json`, `baseline_hall.csv` (every sample),
`baseline_servo.csv` (gripper and joint positions at about 50 Hz) and
`steps.csv` (one row per step: command, servo position, load, current,
temperature, and each sensor's field mean and spread). `steps.csv` is saved
after each squeeze, so an aborted run keeps its data.

### Magnet orientation

The fins only need their magnet stacks the same way round, and even that is
not required. With the gripper open, each fin's own stack dominates its
sensor's Z axis. The script calls a positive Bz the default (+1) and a
negative one reversed (−1). It prints the result after the baseline and
stores it in `fin_touch.json` as each fin's `polarity`. Every reading is
multiplied by it, so a reversed magnet needs no rework and both fins give
the same numbers. Which physical pole faces the sensor at +1 is FILL: not
yet checked on a board.

## The fit

`record` fits at the end; to fit again, for example with other options:

```bash
uv run tools/touch_sensor/calibrate.py fit fin_touch_run1 --plot
```

It writes one `fin_touch.json` for the gripper, with a section per fin (and
`fin_touch.png` with `--plot`):

- **Contact from the servo.** The jaw stops following the command at
  contact. This is the reference for "in contact" and for the squeeze: jaw
  travel past first touch, per jaw, at 11.60 mm per servo radian (jaw travel
  / servo travel from [`simulation/README.md`](../../simulation/README.md)).
- **Baseline** `B0(pos)`: the field with no contact per jaw position, from
  stage 2. `dB = B − B0(pos)` is what bending the fin adds.
- **Contact threshold**: `--margin` (1.5) × the 99th percentile of `|dB|`
  while the arm moved in stage 2.
- **Per point**, from the straight squeezes: the direction of `dB` (unit
  vector) and two monotone tables, `|dB|` → servo load above free motion and
  `|dB|` → squeeze. A live reading takes the point whose direction is closest
  and reads its tables.
- **Newtons, only if you measured them**: `--stall-force-n` with the grip
  force you measured at 0 % (for example on a kitchen scale) scales the load
  linearly. Without it the force stays in servo load units (0.1 % of the
  servo's maximum torque), which is a torque reading through the rack and
  pinion, not a force measurement.

The diagonal squeezes are not fitted; they test the fit. Both fins carry the
same force there (one servo, the obstacle between them) but are touched at
different points, so they show whether the location guess and the load
tables hold when location and force do not move together.

The report, per fin:

| Line | Read it as |
|---|---|
| `magnet polarity` | +1 default, −1 reversed and handled |
| `arm motion, p99 \|dB\|` | how far the reading moves without contact: pose + inertia/noise, and the threshold set from it |
| `rows above threshold before servo contact` | should be 0; otherwise a magnetic obstacle or drift |
| `sensor +n steps later, squeeze …` | how far the jaw went past first touch before the sensor crossed the threshold |
| `straight (fitted)` | errors on the data it was fitted to |
| `straight, opening (hysteresis)` | the same tables while the gripper opens: how far the release path differs |
| `diagonal (not fitted)` | the test: load error and location hits on squeezes it has not seen |
| `left/right directions agree` | with two ears: 1.0 = both fins read alike after the polarity |

If the points' directions are nearly the same, the location guess is not
reliable and the load tables of the points will disagree; use `load_pooled`
instead.

## Using a calibration

```python
from model import load_calibration    # tools/touch_sensor on the path

fins, cal = load_calibration("fin_touch_run1/fin_touch.json")
r = fins["left"].update(b_raw_mT, gripper_pos_ticks)  # that fin's sensor as streamed, Present_Position
# r["contact"], r["location"], r["load"], r["squeeze_mm"], r["force_n"] (with --stall-force-n)
```

Each fin's section names its sensor's bus (`D4D5` or `D6D7`) and applies its
polarity itself. `calibrate.py live fin_touch.json` prints both fins live,
reading the gripper position from the servo.

The baseline is tied to the sensor's offset at the time; re-run the sequence
after re-mounting an ear, changing a fin or if `live` shows contact with
nothing touching.

## Tests

```bash
cd tools/touch_sensor && uv run --with pytest --with numpy --with pyserial pytest -q
```
