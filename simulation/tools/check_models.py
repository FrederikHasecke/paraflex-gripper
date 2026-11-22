"""Sanity checks for the generated ParaFlex models.

    python simulation/tools/check_models.py [--render OUT_DIR]

1. Loads every generated MJCF and the URDF in MuJoCo.
2. Arm: drives the gripper actuator closed/open and checks the jaw travel and
   that both jaws stay symmetric.
3. Gripper test rig: lowers onto a box, closes, lifts, and reports whether the
   box came along and the squeeze force, for a range of box masses.
4. Servo: its shaft lies on the pinion axis, and it touches no moving part
   anywhere in the jaw travel.
"""
import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parents[1]


def settle(m, d, seconds):
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)


def check_arm():
    m = mujoco.MjModel.from_xml_path(str(SIM / "scene_so101_paraflex.xml"))
    d = mujoco.MjData(m)
    a = m.actuator("gripper")
    jl, jr = m.joint("paraflex_left_jaw"), m.joint("paraflex_right_jaw")
    print(f"arm: nbody={m.nbody} njnt={m.njnt} nu={m.nu}  gripper_link mass="
          f"{m.body('gripper').mass[0]*1e3:.0f} g")
    for target, label in ((a.ctrlrange[1], "open"), (a.ctrlrange[0], "closed")):
        d.ctrl[a.id] = target
        settle(m, d, 1.5)
        ql, qr = d.qpos[jl.qposadr[0]], d.qpos[jr.qposadr[0]]
        fl, fr = fin_deflection(m, d)
        print(f"  {label:6s} ctrl={target:.3f} rad  holders left={ql*1e3:6.2f} right={qr*1e3:6.2f} mm"
              f"  fin-tip deflection {fl*1e3:4.1f}/{fr*1e3:4.1f} mm")
    tcp = d.site("gripperframe").xpos
    print(f"  gripperframe world pos at home: {np.round(tcp, 4)}")
    # Left jaw body axes = ParaFlex assembly axes. At home (all arm joints 0 =
    # LeRobot calibration middle) they should be world-aligned: fingers +X,
    # jaws +-Y, camera side +Z.
    Rj = d.body("paraflex_left_jaw").xmat.reshape(3, 3)
    for i, label in enumerate(("fingers (+X)", "left jaw opens (+Y)", "camera side (+Z)")):
        print(f"  {label:20s} world dir {np.round(Rj[:, i], 3)}")


def fin_deflection(m, d):
    """Fin-tip deflection [m] of the left and right fin (> 0 = pushed back),
    along the jaw's opening axis, relative to the unloaded fin."""
    d0 = mujoco.MjData(m)
    mujoco.mj_kinematics(m, d0)
    out = []
    for s in ("left", "right"):
        jaw, tip = m.body(f"paraflex_{s}_jaw").id, m.body(f"paraflex_{s}_fin_tip").id
        rel = [dd.xmat[jaw].reshape(3, 3).T @ (dd.xpos[tip] - dd.xpos[jaw]) for dd in (d, d0)]
        out.append(rel[0][1] - rel[1][1])
    return tuple(out)


def fin_geoms(m, side):
    """Collision geoms of one fin (every Fin Ray part plus the root block)."""
    pre = f"paraflex_{side}_fin_"
    return {g for g in range(m.ngeom)
            if (m.geom(g).name or "").startswith(pre) and m.geom_contype[g]}


def fin_force(m, d, fin_geoms_, other_body):
    """Squeeze [N]: contact force of one fin on a body along the jaw axis
    (what a kitchen scale between the fins reads). The fin wraps, so contact
    normals tilt; their component along the jaw axis is what squeezes."""
    axis = d.xmat[m.body("paraflex_left_jaw").id].reshape(3, 3)[:, 1]
    f, total = np.zeros(6), np.zeros(3)
    for i in range(d.ncon):
        c = d.contact[i]
        if (c.geom1 in fin_geoms_ or c.geom2 in fin_geoms_) and other_body in (
                m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]):
            mujoco.mj_contactForce(m, d, i, f)
            # Force of geom1 on geom2, in the contact frame -> world.
            fw = c.frame.reshape(3, 3).T @ f[:3]
            total += fw if c.geom1 in fin_geoms_ else -fw
    return abs(float(total @ axis))


def ramp(m, d, act, target, speed):
    """Move a position actuator to target at a constant speed [m/s].

    Lower and lift at 0.1 m/s like an arm would; a step to the target would
    accelerate the gripper and the box at hundreds of g, which whips the soft
    fins and which no 7 N grip holds.
    """
    step = speed * m.opt.timestep * np.sign(target - d.ctrl[act])
    while abs(target - d.ctrl[act]) > abs(step):
        d.ctrl[act] += step
        mujoco.mj_step(m, d)
    d.ctrl[act] = target


def grasp(mass):
    """Lower onto the box, close at 0 %, lift.

    Returns (lift in m, squeeze in N, gripper reading in %, fin deflection in m).
    """
    m = mujoco.MjModel.from_xml_path(str(SIM / "paraflex_gripper_test.xml"))
    box = m.body("box").id
    m.body_inertia[box] *= mass / m.body_mass[box]
    m.body_mass[box] = mass
    d = mujoco.MjData(m)
    lift, grip = m.actuator("lift").id, m.actuator("gripper").id
    fin = fin_geoms(m, "left")
    d.ctrl[grip] = m.actuator("gripper").ctrlrange[1]
    d.ctrl[lift] = 0.0
    settle(m, d, 0.5)
    ramp(m, d, lift, -0.185, 0.1)
    settle(m, d, 0.5)
    d.ctrl[grip] = 0.0
    settle(m, d, 2.0)
    z0 = d.xpos[box][2]
    ramp(m, d, lift, 0.0, 0.1)
    settle(m, d, 0.5)
    jl = m.joint("paraflex_left_jaw")
    lo, hi = jl.range
    pct = 100 * (d.qpos[jl.qposadr[0]] - lo) / (hi - lo)
    return d.xpos[box][2] - z0, fin_force(m, d, fin, box), pct, fin_deflection(m, d)[0]


def check_grasp():
    """Squeeze force (cf. the kitchen-scale test) and a payload sweep."""
    print("grasp test (30 mm box, closed at 0 %, lifted 185 mm):")
    ok = True
    for mass in (0.05, 0.2, 0.4, 0.7, 1.0, 1.5, 2.0):
        dz, force, pct, defl = grasp(mass)
        held = dz > 0.1
        print(f"  {mass*1e3:5.0f} g  -> {'LIFTED ' if held else 'DROPPED'}"
              f"  squeeze {force:4.1f} N  gripper reading {pct:4.1f} %"
              f"  fin-tip deflection {defl*1e3:4.1f} mm")
        if mass == 0.05:
            ok = held
    return ok


def check_servo():
    """Servo shaft on the pinion axis; no contact with the jaws or fins."""
    sys.path.insert(0, str(Path(__file__).parent))
    import build_models  # noqa: PLC0415
    off, ang = build_models.servo_alignment()
    horn, _ = build_models.servo_shaft()
    ok = off <= 0.5 and ang <= 1.0
    print(f"servo: shaft {off:.2f} mm / {ang:.2f} deg from the pinion axis, horn face "
          f"at x = {horn[0]:.2f} mm  {'ok' if ok else 'MISALIGNED'}")
    m = mujoco.MjModel.from_xml_path(str(SIM / "scene_so101_paraflex.xml"))
    d = mujoco.MjData(m)
    servo, a = m.geom("paraflex_servo_collision").id, m.actuator("gripper")
    for target in np.linspace(a.ctrlrange[1], a.ctrlrange[0], 5):
        d.ctrl[a.id] = target
        settle(m, d, 0.5)
        hits = {m.body(m.geom_bodyid[c.geom1 + c.geom2 - servo]).name
                for c in d.contact[:d.ncon] if servo in (c.geom1, c.geom2)}
        if hits:
            print(f"  servo touches {sorted(hits)} at ctrl={target:.2f} rad")
            ok = False
    return ok


def check_urdf():
    m = mujoco.MjModel.from_xml_path(str(SIM / "so101_paraflex.urdf"))
    print(f"urdf: loads in MuJoCo (nbody={m.nbody}, njnt={m.njnt}); "
          "note MuJoCo ignores <mimic>")


def render(out: Path):
    out.mkdir(parents=True, exist_ok=True)
    for xml, cam_kw, name in (
        ("scene_so101_paraflex.xml", dict(lookat=(0.33, 0.0, 0.2), distance=0.5,
                                          azimuth=200, elevation=-15), "arm.png"),
        ("paraflex_gripper_test.xml", dict(lookat=(0, 0, 0.17), distance=0.35,
                                           azimuth=60, elevation=-10), "gripper.png"),
        ("paraflex_gripper_test.xml", dict(lookat=(0, 0, 0.2), distance=0.3,
                                           azimuth=0, elevation=0), "gripper_side.png"),
    ):
        m = mujoco.MjModel.from_xml_path(str(SIM / xml))
        d = mujoco.MjData(m)
        if "gripper" in [m.actuator(i).name for i in range(m.nu)]:
            d.ctrl[m.actuator("gripper").id] = m.actuator("gripper").ctrlrange[1] * 0.6
        settle(m, d, 1.0)
        from PIL import Image  # noqa: PLC0415
        with mujoco.Renderer(m, 480, 640) as r:
            cam = mujoco.MjvCamera()
            for k, v in cam_kw.items():
                setattr(cam, k, v)
            r.update_scene(d, cam)
            Image.fromarray(r.render()).save(out / name)
            print("rendered", out / name)
            # What the wrist camera sees (compare with a real frame).
            r.update_scene(d, camera="wrist_cam")
            Image.fromarray(r.render()).save(out / f"wrist_cam_{name}")
            print("rendered", out / f"wrist_cam_{name}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--render", type=Path)
    args = ap.parse_args()
    check_arm()
    grasp_ok = check_grasp()
    servo_ok = check_servo()
    check_urdf()
    if args.render:
        render(args.render)
    if not grasp_ok:
        sys.exit("FAILED: the 50 g grasp test dropped the box")
    if not servo_ok:
        sys.exit("FAILED: the servo is misplaced (see servo_pose.json / the .blend)")
