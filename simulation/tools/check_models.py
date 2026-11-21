"""Sanity checks for the generated ParaFlex models.

    python simulation/tools/check_models.py [--render OUT_DIR]

1. Loads every generated MJCF and the URDF in MuJoCo.
2. Arm: drives the gripper actuator closed/open and checks the jaw travel and
   that both jaws stay symmetric.
3. Gripper test rig: lowers onto a box, closes, lifts, and reports whether the
   box came along.
"""
import argparse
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
        print(f"  {label:6s} ctrl={target:.3f} rad  left={ql*1e3:6.2f} mm  right={qr*1e3:6.2f} mm"
              f"  fin gap={(ql+qr)*1e3:5.1f} mm")
    tcp = d.site("gripperframe").xpos
    print(f"  gripperframe world pos at home: {np.round(tcp, 4)}")
    # Left jaw body axes = ParaFlex assembly axes. At home (all arm joints 0 =
    # LeRobot calibration middle) they should be world-aligned: fingers +X,
    # jaws +-Y, camera side +Z.
    Rj = d.body("paraflex_left_jaw").xmat.reshape(3, 3)
    for i, label in enumerate(("fingers (+X)", "left jaw opens (+Y)", "camera side (+Z)")):
        print(f"  {label:20s} world dir {np.round(Rj[:, i], 3)}")


def check_grasp():
    m = mujoco.MjModel.from_xml_path(str(SIM / "paraflex_gripper_test.xml"))
    d = mujoco.MjData(m)
    lift, grip = m.actuator("lift").id, m.actuator("gripper").id
    box = m.body("box").id
    d.ctrl[grip] = m.actuator("gripper").ctrlrange[1]
    d.ctrl[lift] = 0.0
    settle(m, d, 0.5)
    d.ctrl[lift] = -0.185
    settle(m, d, 1.5)
    d.ctrl[grip] = 0.0
    settle(m, d, 1.5)
    z0 = d.xpos[box][2]
    d.ctrl[lift] = 0.0
    settle(m, d, 2.0)
    z1 = d.xpos[box][2]
    ok = z1 - z0 > 0.1
    print(f"grasp test: box z {z0:.3f} -> {z1:.3f} m  -> {'LIFTED' if ok else 'DROPPED'}")
    return m, d, ok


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
    ):
        m = mujoco.MjModel.from_xml_path(str(SIM / xml))
        d = mujoco.MjData(m)
        if "gripper" in [m.actuator(i).name for i in range(m.nu)]:
            d.ctrl[m.actuator("gripper").id] = m.actuator("gripper").ctrlrange[1] * 0.6
        settle(m, d, 1.0)
        with mujoco.Renderer(m, 480, 640) as r:
            cam = mujoco.MjvCamera()
            for k, v in cam_kw.items():
                setattr(cam, k, v)
            r.update_scene(d, cam)
            from PIL import Image  # noqa: PLC0415
            Image.fromarray(r.render()).save(out / name)
        print("rendered", out / name)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--render", type=Path)
    args = ap.parse_args()
    check_arm()
    check_grasp()
    check_urdf()
    if args.render:
        render(args.render)
