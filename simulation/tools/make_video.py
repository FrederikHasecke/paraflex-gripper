"""Render a short clip of the SO-101 + ParaFlex picking up a soft raspberry.

    MUJOCO_GL=egl python simulation/tools/make_video.py [--out media/videos/sim-raspberry.webm]

The output format follows the extension: .webm (VP9) or .mp4 (H.264). Turn it
into the README GIF with tools/make-gif.sh.

Writes simulation/scene_raspberry.xml (the arm, two plates and a soft
raspberry, which you can also open in the viewer), plans the pick and place
with a small IK solver, simulates it and encodes the frames with ffmpeg.
The wrist-camera view is shown as an inset.
"""
from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

import mujoco
import numpy as np

SIM = Path(__file__).resolve().parents[1]
ROOT = SIM.parent
ARM = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
# Gentle grasp: close to 30 % of the calibrated range, not 0 %. The Fin Ray
# fins then squeeze the raspberry with about 1.5 N; at 0 % it would be about
# 4.3 N, enough to crush one. The ctrl values are derived from the model's
# gripper actuator range in plan(), so they follow a recalibration.
GRASP_FRACTION = 0.30

PICK = np.array([0.20, 0.10, 0.0])   # raspberry on the left plate
PLACE = np.array([0.20, -0.10, 0.0])  # empty plate on the right
PLATE_TOP = 0.008
TILT = 40.0   # deg from vertical for the lifted poses
# Raspberry: semi-axes of the drupelet centres [m], drupelet count, mass [kg]
# and drupelet spring stiffness [N/m].
RASP_R = (0.0095, 0.0095, 0.0105)
RASP_N = 46
RASP_MASS = 0.005
RASP_K = 150.0

SCENE = f"""<mujoco model="paraflex_raspberry">
  <include file="so101_paraflex.xml"/>
  <option timestep="0.001" cone="elliptic" impratio="10"/>
  <visual>
    <headlight diffuse="0.5 0.5 0.5" ambient="0.35 0.35 0.35" specular="0 0 0"/>
    <quality shadowsize="4096"/>
    <global offwidth="1280" offheight="960"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.95 0.95 0.97" rgb2="0.75 0.78 0.82" width="512" height="3072"/>
    <texture type="2d" name="desk" builtin="flat" rgb1="0.62 0.64 0.66" width="16" height="16"/>
    <material name="desk" texture="desk" reflectance="0.05"/>
    <material name="plate" rgba="0.97 0.97 0.97 1" reflectance="0.1"/>
  </asset>
  <worldbody>
    <light pos="0.3 0.4 1.2" dir="-0.2 -0.3 -1" directional="true" diffuse="0.6 0.6 0.6" castshadow="true"/>
    <geom name="desk" size="0 0 0.05" type="plane" material="desk"/>
    <geom name="plate_pick" type="cylinder" size="0.045 {PLATE_TOP / 2}" pos="{PICK[0]} {PICK[1]} {PLATE_TOP / 2}" material="plate"/>
    <geom name="plate_place" type="cylinder" size="0.045 {PLATE_TOP / 2}" pos="{PLACE[0]} {PLACE[1]} {PLATE_TOP / 2}" material="plate"/>
  </worldbody>
</mujoco>
"""


def add_raspberry(spec: mujoco.MjSpec, pos) -> None:
    """A soft raspberry: a rigid core plus sprung drupelet spheres.

    The core is a free body, about 20 mm across and 5 g in all. Each drupelet
    sits on three sprung slide joints, so it gives where it is touched and
    springs back, and the berry squishes locally. The drupelets ride with the
    core, so they turn with the berry. They do not collide with each other.
    """
    b = spec.worldbody.add_body()
    b.name = "raspberry"
    b.pos = pos
    b.add_freejoint()
    core = b.add_geom()
    core.name = "raspberry_core"
    core.type = mujoco.mjtGeom.mjGEOM_ELLIPSOID
    core.size = np.array(RASP_R) - 0.0033
    core.mass = 0.2 * RASP_MASS
    core.rgba = (0.42, 0.02, 0.09, 1)
    golden = (1 + 5 ** 0.5) / 2
    for i in range(RASP_N):          # drupelets on a Fibonacci spiral
        z = 1 - 2 * (i + 0.5) / RASP_N
        r, th = np.sqrt(1 - z * z), 2 * np.pi * i / golden
        d = b.add_body()
        d.name = f"raspberry_drupelet{i}"
        d.pos = np.array([r * np.cos(th), r * np.sin(th), z]) * RASP_R
        for k, ax in enumerate("xyz"):
            j = d.add_joint()
            j.name = f"raspberry_drupelet{i}_{ax}"
            j.type = mujoco.mjtJoint.mjJNT_SLIDE
            j.axis = np.eye(3)[k]
            j.stiffness[0] = RASP_K
            j.damping[0] = 0.05
            j.armature = 1e-4
            j.range = (-0.004, 0.004)
            j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        g = d.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_SPHERE
        g.size[0] = 0.0033
        g.mass = 0.8 * RASP_MASS / RASP_N
        g.contype, g.conaffinity = 2, 1   # touches the gripper and plates, not itself
        g.condim = 6                      # with rolling resistance: bumpy, not a ball
        g.friction = (1.0, 0.02, 0.002)
        g.solref = (0.004, 1)
        g.solimp = (0.95, 0.99, 0.001, 0.5, 2)
        shade = 0.06 * np.sin(1.7 * i)    # slight colour variation per drupelet
        g.rgba = (0.80 + shade, 0.07, 0.25 + shade, 1)


def smooth(a, b, s):
    s = 0.5 - 0.5 * np.cos(np.pi * np.clip(s, 0, 1))
    return a + (b - a) * s


class Arm:
    def __init__(self, m: mujoco.MjModel):
        self.m = m
        self.d = mujoco.MjData(m)
        self.qadr = [m.joint(j).qposadr[0] for j in ARM]
        self.dadr = [m.joint(j).dofadr[0] for j in ARM]
        self.site = m.site("gripperframe").id
        self.jaw = m.body("paraflex_left_jaw").id
        self.lo = np.array([m.joint(j).range[0] for j in ARM])
        self.hi = np.array([m.joint(j).range[1] for j in ARM])

    def ik(self, pos, q0, tilt_deg=0.0, roll=0.0, iters=400):
        """Arm joints that put the TCP at pos, fingers pointing down.

        tilt_deg tips the fingers from vertical toward the base, which keeps
        higher poses within the wrist's range.
        """
        t = np.radians(tilt_deg)
        m, d = self.m, self.d
        q = np.array(q0, float)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        for _ in range(iters):
            d.qpos[self.qadr] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            ep = pos - d.site_xpos[self.site]
            fingers = d.xmat[self.jaw].reshape(3, 3)[:, 0]
            # Only the angle from vertical is constrained; the horizontal
            # direction follows the arm's plane.
            h = np.array([fingers[0], fingers[1], 0.0])
            h = h / np.linalg.norm(h) if np.linalg.norm(h) > 1e-6 else np.array([1.0, 0, 0])
            want = np.cos(t) * np.array([0, 0, -1.0]) + np.sin(t) * h
            er = np.cross(fingers, want)
            mujoco.mj_jacSite(m, d, jp, jr, self.site)
            J = np.vstack([jp[:, self.dadr], 0.3 * jr[:, self.dadr]])
            e = np.concatenate([ep, 0.3 * er])
            J[:, 4] = 0  # wrist roll set separately
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), e)
            q = np.clip(q + dq, self.lo, self.hi)
            q[4] = roll
            if np.linalg.norm(ep) < 2e-4 and np.linalg.norm(er) < 2e-3:
                break
        return q, np.linalg.norm(ep)


def plan(arm: Arm):
    """Key poses (time [s], arm joints, gripper ctrl)."""
    home = np.array([0.0, -1.2, 1.1, 0.9, 0.0])
    grasp_z = PLATE_TOP + 0.017
    keys = []

    def at(p, q0, tilt=0.0):
        q, err = arm.ik(np.asarray(p, float), q0, tilt, roll=0.0)
        assert err < 2e-3, f"IK did not reach {p}: {err * 1e3:.1f} mm"
        return q

    seed = np.array([0.0, -0.5, 0.5, 1.5, 0.0])  # fingers roughly down
    above_pick = at(PICK + [0, 0, grasp_z + 0.035], seed)
    pick = at(PICK + [0, 0, grasp_z], above_pick)
    lift = at(PICK + [0, 0, grasp_z + 0.09], pick, tilt=TILT)
    above_place = at(PLACE + [0, 0, grasp_z + 0.09], lift, tilt=TILT)
    place = at(PLACE + [0, 0, grasp_z + 0.003], seed)
    retreat = at(PLACE + [0, 0, grasp_z + 0.035], place)
    t = 0.0
    lo, hi = arm.m.actuator("gripper").ctrlrange
    open_, closed = hi, lo + GRASP_FRACTION * (hi - lo)   # 100 % and the gentle grasp
    for dt, q, g in ((0.0, home, open_), (1.6, above_pick, open_), (1.0, pick, open_),
                     (1.2, pick, closed), (1.4, lift, closed), (1.6, above_place, closed),
                     (1.0, place, closed), (1.0, place, open_), (1.0, retreat, open_),
                     (1.4, home, open_), (0.6, home, open_)):
        t += dt
        keys.append((t, q, g))
    return keys


def target(keys, t):
    for (t0, q0, g0), (t1, q1, g1) in zip(keys, keys[1:]):
        if t <= t1:
            s = (t - t0) / max(t1 - t0, 1e-9)
            return smooth(q0, q1, s), smooth(g0, g1, s)
    return keys[-1][1], keys[-1][2]


def setup_scene():
    """Write scene_raspberry.xml, compile it and settle the raspberry on its plate.

    Returns (model, data, arm, keys, arm actuator ids, gripper actuator id),
    with the data at t = 0 in the first key pose. Shared with export_animation.py.
    """
    scene = SIM / "scene_raspberry.xml"
    scene.write_text(SCENE)
    spec = mujoco.MjSpec.from_file(str(scene))
    add_raspberry(spec, PICK + [0, 0, PLATE_TOP + 0.0124])
    m = spec.compile()
    scene.write_text("<!-- Generated by simulation/tools/make_video.py -->\n" + spec.to_xml())
    d = mujoco.MjData(m)
    arm = Arm(m)
    keys = plan(arm)
    act = [m.actuator(j).id for j in ARM]
    grip = m.actuator("gripper").id
    d.qpos[arm.qadr] = keys[0][1]
    d.ctrl[act] = keys[0][1]
    d.ctrl[grip] = keys[0][2]
    # Let the raspberry settle on its plate, re-centre it, settle again.
    fj = m.body("raspberry").jntadr[0]
    qa = m.jnt_qposadr[fj]
    for _ in range(2):
        for _ in range(int(1.0 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        d.qpos[qa:qa + 2] = PICK[:2]
        d.qvel[:] = 0
    for _ in range(int(0.5 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    d.time = 0.0
    mujoco.mj_forward(m, d)
    return m, d, arm, keys, act, grip


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=ROOT / "media/videos/sim-raspberry.webm")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--size", type=int, nargs=2, default=(960, 720))
    args = ap.parse_args()

    m, d, arm, keys, act, grip = setup_scene()

    W, H = args.size
    iw, ih = W // 4, H // 4
    out = args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    if out.suffix == ".webm":
        codec = ["-c:v", "libvpx-vp9", "-b:v", "0", "-crf", "34", "-row-mt", "1"]
    else:
        codec = ["-c:v", "libx264", "-crf", "23", "-preset", "slow", "-movflags", "+faststart"]
    ff = subprocess.Popen(
        ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(args.fps), "-i", "-", *codec, "-pix_fmt", "yuv420p",
         str(out)], stdin=subprocess.PIPE)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = (0.175, 0.0, 0.115)
    cam.distance, cam.azimuth, cam.elevation = 0.43, 195, -20
    berry = m.body("raspberry").id
    steps = round(1 / args.fps / m.opt.timestep)
    duration = keys[-1][0]
    max_z = 0.0
    with mujoco.Renderer(m, H, W) as r, mujoco.Renderer(m, ih, iw) as ri:
        for frame in range(int(duration * args.fps)):
            for _ in range(steps):
                q, g = target(keys, d.time)
                d.ctrl[act], d.ctrl[grip] = q, g
                mujoco.mj_step(m, d)
            r.update_scene(d, cam)
            img = r.render().copy()
            ri.update_scene(d, camera="wrist_cam")
            inset = ri.render()
            # Wrist-camera inset, top left (empty sky/desk there), white frame.
            img[8:16 + ih, 8:16 + iw] = 255
            img[12:12 + ih, 12:12 + iw] = inset
            ff.stdin.write(img.tobytes())
            max_z = max(max_z, d.xpos[berry][2])
    ff.stdin.close()
    ff.wait()
    end = d.xpos[berry]
    print(f"raspberry: centre lifted to {max_z * 1e3:.0f} mm above the desk, ends at "
          f"{np.round(end[:2], 3)} (place target {PLACE[:2]})")
    print(f"wrote {out} ({duration:.1f} s, {out.stat().st_size / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
