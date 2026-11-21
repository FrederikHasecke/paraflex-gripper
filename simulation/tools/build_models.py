"""Generate the SO-101 + ParaFlex simulation models (MJCF and URDF).

    python simulation/tools/build_models.py [--so101 PATH]

Inputs
  * The upstream SO-101 description (TheRobotStudio/SO-ARM100, Simulation/SO101,
    pinned revision below), by default from references/SO-ARM100/.
  * The ParaFlex meshes in simulation/assets/paraflex/, written by
    simulation/tools/export_meshes.py in the ParaFlex assembly frame (mm).

Outputs (in simulation/)
  so101_paraflex.xml        MJCF: SO-101 follower with the ParaFlex gripper
  scene_so101_paraflex.xml  MJCF: the arm above with floor and lights
  paraflex_gripper_test.xml MJCF: the gripper alone on a lift, with a test box
  so101_paraflex.urdf       URDF: same robot (jaws as prismatic + mimic)
  assets/so101/             SO-101 meshes copied from upstream (unchanged)

Every number that is estimated rather than measured is in PARAMS and marked
ESTIMATE. Replace those first; then rerun this script.
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SIM = ROOT / "simulation"
SO101_REV = "a758567c3978dfeefe282ede0500085a48fe8f78"

MM = 1e-3
PARAMS = dict(
    # --- Mount: ParaFlex assembly frame -> SO-101 gripper_link frame -----------
    # None = "upright at the calibration middle pose": with every arm joint at
    # 0 rad (LeRobot's calibrated middle, 2047 ticks), the assembly frame is
    # aligned with the world: fingers forward (+X), jaws left/right (+-Y),
    # camera mount on top (+Z). This is 90 deg about the roll axis from the
    # stock SO-101 gripper, whose jaws open up/down. Computed from the upstream
    # model by mount_rotation(); set a 3x3 matrix here to override it.
    mount_R=None,
    # Centre of the rear mounting boss (wrist-roll horn face) in the assembly
    # frame, measured from body-paraflex.stl, and where it lands in
    # gripper_link: on the roll axis, at the face of the stock
    # wrist_roll_follower (z = 0.95 mm).
    boss_center_mm=[-29.725, 0.0103, 35.191],
    horn_face_in_gripper_link=[0.0, 0.0, 0.00095],
    # --- Kinematics -------------------------------------------------------------
    pinion_axis_mm=[0.0103, 35.191],      # (y, z) of the pinion axis
    # Per-jaw travel from "fin tips touching" (q = 0) to the pose the meshes
    # are exported in (fully open). Geometry: fin tip inner face at y = 22.92 mm.
    jaw_travel=22.92 * MM,
    # --- Gripper servo, from the LeRobot follower calibration -------------------
    # ~/.cache/huggingface/lerobot/calibration/robots/so_follower/
    # my_follower_arm.json (2026-11-21). Update with --calibration PATH.
    gripper_range_ticks=[1279, 2780],
    # ESTIMATE: which end of the calibrated range is open. LeRobot reports the
    # gripper as 0..100 % of this range; True = 100 % is open, like the stock
    # gripper.
    open_at_range_max=True,
    # Fin-tip gap at 100 %, measured on the printed gripper (2026-11-21).
    # The meshes are exported at 45.84 mm, slightly short of fully open.
    gap_open_mm=50.0,
    # Pinion pitch radius: 18 teeth, tip radius 13.83 mm -> ~12.45 mm.
    pinion_pitch_radius=12.45 * MM,
    # Fin-tip gap at 0 %, measured (2026-11-21). Negative = overtravel: when
    # the fin tips touch, the fin holders are still 3.4 mm apart, and closing
    # them fully squeezes the compliant fins into each other (grip preload).
    # None = derive it from the open gap, pinion_pitch_radius and servo travel.
    gap_closed_mm=-3.4,
    # Tool centre point between the fin tips, assembly frame.
    tcp_mm=[90.0, 0.0103, 35.191],
    # --- Masses (kg) — ESTIMATE all; weigh the printed parts --------------------
    mass_body=0.050,          # PLA, 72.6 cm^3 solid, ~2 walls / 20 % infill
    mass_servo=0.055,         # Feetech STS3215
    mass_carrier=0.012,       # PLA finger carrier
    mass_fin=0.012,           # TPU 95A fin, 100 % infill
    mass_pinion=0.002,
    # Servo body: approximated as a box on the pinion axis behind the gear.
    # ESTIMATE: centre and size (mm) in the assembly frame.
    servo_box_center_mm=[-5.0, 0.0103, 35.191],
    servo_box_half_mm=[22.5, 12.0, 17.5],
    # --- Contact ----------------------------------------------------------------
    fin_friction=[1.2, 0.02, 0.001],   # TPU on most objects; ESTIMATE
    fin_solref=[0.01, 1.0],            # softer than default; Fin Ray proxy
    fin_solimp=[0.9, 0.95, 0.002, 0.5, 2.0],
)

SO101_MESHES = [
    "base_motor_holder_so101_v1", "base_so101_v2", "motor_holder_so101_base_v1",
    "motor_holder_so101_wrist_v1", "rotation_pitch_so101_v1",
    "sts3215_03a_no_horn_v1", "sts3215_03a_v1", "under_arm_so101_v1",
    "upper_arm_so101_v1", "waveshare_mounting_plate_so101_v2",
    "wrist_roll_pitch_so101_v2",
]
# Stock parts that ParaFlex replaces.
REMOVED_MESHES = ["wrist_roll_follower_so101_v1", "moving_jaw_so101_v1"]
PARAFLEX_MESHES = ["body", "pinion", "finger_carrier", "soft_fin"]


# ----------------------------------------------------------------------------- math
def mat2quat(R) -> np.ndarray:
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).flatten())
    return q


def mat2rpy(R) -> tuple[float, float, float]:
    R = np.asarray(R, float)
    pitch = math.asin(-max(-1.0, min(1.0, R[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    return roll, pitch, yaw


def rot_x_pi() -> np.ndarray:
    return np.diag([1.0, -1.0, -1.0])


def servo_range(p=PARAMS) -> float:
    """Calibrated gripper servo travel in radians (STS3215: 4096 ticks/turn)."""
    lo, hi = p["gripper_range_ticks"]
    return (hi - lo) * 2 * math.pi / 4096


def jaw_limits(p=PARAMS) -> tuple[float, float]:
    """Jaw joint range [m]: half the fin-tip gap at 0 % and at 100 %.

    q < 0 means the fin tips are pushed past each other (overtravel).
    """
    q_hi = p["gap_open_mm"] / 2 * MM
    if p["gap_closed_mm"] is None:
        return q_hi - p["pinion_pitch_radius"] * servo_range(p), q_hi
    return p["gap_closed_mm"] / 2 * MM, q_hi


def derived_pitch_radius(p=PARAMS) -> float:
    """Effective pinion radius [m] = jaw travel / servo travel."""
    q0, q1 = jaw_limits(p)
    return (q1 - q0) / servo_range(p)


def mount_rotation(so101_xml: Path) -> np.ndarray:
    """mount_R that makes the assembly frame world-aligned at the home pose."""
    m = mujoco.MjModel.from_xml_path(str(so101_xml))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)  # qpos = 0: LeRobot calibration middle
    return d.body("gripper").xmat.reshape(3, 3).T.copy()


def frames(p=PARAMS):
    """Return the poses (in the parent frame) used by MJCF and URDF.

    base:  assembly frame in gripper_link
    left:  +Y jaw body in the assembly frame at q = 0 (closed)
    right: -Y jaw body (left rotated 180 deg about the pinion axis)
    Jaw joints slide along their body's +Y; q = jaw opening in metres.
    """
    R = np.array(p["mount_R"], float)
    boss = np.array(p["boss_center_mm"]) * MM
    t = np.array(p["horn_face_in_gripper_link"]) - R @ boss
    T = p["jaw_travel"]
    c = np.array([0.0, *p["pinion_axis_mm"]]) * MM
    Rx = rot_x_pi()
    left_pos = np.array([0.0, -T, 0.0])
    right_pos = (c - Rx @ c) + Rx @ np.array([0.0, -T, 0.0])
    return dict(base=(t, R), left=(left_pos, np.eye(3)), right=(right_pos, Rx))


# ----------------------------------------------------------------------------- MJCF
def add_paraflex(spec: mujoco.MjSpec, parent: mujoco.MjsBody, pos, R, p=PARAMS,
                 prefix: str = "") -> None:
    """Add the ParaFlex geoms to *parent* (rigidly) and the two jaw bodies."""
    f = frames(p)
    q_base = mat2quat(R)
    T, r = p["jaw_travel"], derived_pitch_radius(p)
    q_lo, q_hi = jaw_limits(p)

    def mesh_geom(body, mesh, *, pos_=(0, 0, 0), quat=(1, 0, 0, 0), visual, mass=0.0,
                  material, name=None):
        g = body.add_geom()
        if name:
            g.name = prefix + name
        g.type = mujoco.mjtGeom.mjGEOM_MESH
        g.meshname = "paraflex_" + mesh
        g.pos, g.quat = pos_, quat
        g.material = material
        if visual:
            g.contype = g.conaffinity = 0
            g.group = 2
            g.density = 0
        else:
            g.group = 3
            g.mass = mass
        return g

    # Base: body + pinion (static visual) + servo mass, fixed to the parent.
    for mesh, mass in (("body", p["mass_body"]), ("pinion", p["mass_pinion"])):
        mesh_geom(parent, mesh, pos_=pos, quat=q_base, visual=True, material="paraflex_pla")
        mesh_geom(parent, mesh, pos_=pos, quat=q_base, visual=False, mass=mass,
                  material="paraflex_pla", name=f"paraflex_{mesh}_collision")
    servo = parent.add_geom()
    servo.name = prefix + "paraflex_servo_mass"
    servo.type = mujoco.mjtGeom.mjGEOM_BOX
    servo.size = np.array(p["servo_box_half_mm"]) * MM
    servo.pos = np.asarray(pos) + R @ (np.array(p["servo_box_center_mm"]) * MM)
    servo.quat = q_base
    servo.contype = servo.conaffinity = 0
    servo.group = 4
    servo.mass = p["mass_servo"]
    servo.rgba = (0.1, 0.1, 0.1, 0.5)

    site = parent.add_site()
    site.name = prefix + "gripperframe"
    site.pos = np.asarray(pos) + R @ (np.array(p["tcp_mm"]) * MM)
    # Stock convention: site z axis = approach direction (assembly +X).
    site.quat = mat2quat(R @ np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float))
    site.group = 3

    # Jaws.
    for side in ("left", "right"):
        jpos, jR = f[side]
        body = parent.add_body()
        body.name = f"{prefix}paraflex_{side}_jaw"
        body.pos = np.asarray(pos) + R @ jpos
        body.quat = mat2quat(R @ jR)
        j = body.add_joint()
        j.name = f"{prefix}paraflex_{side}_jaw"
        j.type = mujoco.mjtJoint.mjJNT_SLIDE
        j.axis = (0, 1, 0)
        j.range = (q_lo, q_hi)
        j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        if side == "left":
            # STS3215 joint properties reflected through the pinion (q = r * theta).
            j.armature = 0.028 / r**2
            j.damping[0] = 0.60 / r**2
            j.frictionloss = 0.052 / r
        else:
            j.armature = 0.01
            j.damping[0] = 0.1
        mesh_geom(body, "finger_carrier", visual=True, material="paraflex_pla")
        mesh_geom(body, "finger_carrier", visual=False, mass=p["mass_carrier"],
                  material="paraflex_pla", name=f"paraflex_{side}_carrier_collision")
        mesh_geom(body, "soft_fin", visual=True, material="paraflex_tpu")
        fin = mesh_geom(body, "soft_fin", visual=False, mass=p["mass_fin"],
                        material="paraflex_tpu", name=f"paraflex_{side}_fin_collision")
        fin.friction = p["fin_friction"]
        fin.solref = p["fin_solref"]
        fin.solimp = p["fin_solimp"]
        fin.condim = 4

    eq = spec.add_equality()
    eq.name = prefix + "paraflex_jaw_coupling"
    eq.type = mujoco.mjtEq.mjEQ_JOINT
    eq.name1 = f"{prefix}paraflex_right_jaw"
    eq.name2 = f"{prefix}paraflex_left_jaw"
    eq.data[:5] = (0, 1, 0, 0, 0)
    eq.solref = (0.002, 1.0)

    ex = spec.add_exclude()
    ex.bodyname1 = f"{prefix}paraflex_left_jaw"
    ex.bodyname2 = f"{prefix}paraflex_right_jaw"
    ex.name = prefix + "paraflex_jaws"

    # Position actuator in servo radians measured from the closed end of the
    # calibrated range: ctrl = (q - q_lo) / r. Force on the jaw = torque / r.
    kp = 998.22
    a = spec.add_actuator()
    a.name = prefix + "gripper"
    a.trntype = mujoco.mjtTrn.mjTRN_JOINT
    a.target = f"{prefix}paraflex_left_jaw"
    a.gear[0] = 1.0 / r
    a.set_to_position(kp=kp, kv=2.731)
    a.biasprm[0] = kp * q_lo / r
    a.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
    a.forcerange = (-3.35, 3.35)
    a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
    a.ctrlrange = (0.0, servo_range(p))


def add_paraflex_assets(spec: mujoco.MjSpec) -> None:
    for m in PARAFLEX_MESHES:
        mesh = spec.add_mesh()
        mesh.name = "paraflex_" + m
        mesh.file = f"paraflex/{m}.stl"
        mesh.scale = (MM, MM, MM)
    for name, rgba in (("paraflex_pla", (0.85, 0.85, 0.85, 1)),
                       ("paraflex_tpu", (0.15, 0.55, 0.85, 1))):
        mat = spec.add_material()
        mat.name = name
        mat.rgba = rgba


def build_arm_mjcf(so101_dir: Path) -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(str(so101_dir / "so101_new_calib.xml"))
    spec.modelname = "so101_paraflex"
    spec.meshdir = "assets"
    spec.modelfiledir = str(SIM)
    for m in spec.meshes:
        m.file = "so101/" + Path(m.file).name

    grip = spec.body("gripper")
    spec.delete(spec.body("moving_jaw_so101_v1"))
    for g in list(grip.geoms):
        if g.meshname in REMOVED_MESHES or g.meshname == "sts3215_03a_v1":
            spec.delete(g)
    spec.delete(spec.site("gripperframe"))
    if (act := spec.actuator("gripper")) is not None:  # may go with its joint
        spec.delete(act)
    for m in REMOVED_MESHES:
        spec.delete(spec.mesh(m))
    for name in [m.name for m in spec.materials]:
        if any(r in name for r in REMOVED_MESHES):
            spec.delete(spec.material(name))

    add_paraflex_assets(spec)
    t, R = frames()["base"]
    add_paraflex(spec, grip, t, R)
    # gripper_link keeps an explicit <inertial>; replace the stock values with
    # those of the ParaFlex base geoms (body + pinion + servo box).
    mass, ipos, iquat, inertia = base_inertia(t, R)
    grip.mass, grip.ipos, grip.iquat, grip.inertia = mass, ipos, iquat, inertia
    grip.fullinertia = np.full(6, np.nan)  # upstream sets fullinertia; unset it
    return spec


def base_inertia(t, R):
    """Mass properties of the geoms add_paraflex() fixes to its parent body."""
    tmp = mujoco.MjSpec()
    tmp.meshdir = "assets"
    tmp.modelfiledir = str(SIM)
    add_paraflex_assets(tmp)
    body = tmp.worldbody.add_body()
    body.name = "probe"
    add_paraflex(tmp, body, t, R)
    m = tmp.compile()
    b = m.body("probe")
    return b.mass[0], b.ipos.copy(), b.iquat.copy(), b.inertia.copy()


def build_test_mjcf() -> mujoco.MjSpec:
    """Gripper alone, fingers pointing down, on a vertical lift; box on the floor."""
    spec = mujoco.MjSpec()
    spec.modelname = "paraflex_gripper_test"
    spec.compiler.degree = False
    spec.meshdir = "assets"
    spec.modelfiledir = str(SIM)
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    add_paraflex_assets(spec)
    w = spec.worldbody
    floor = w.add_geom()
    floor.type = mujoco.mjtGeom.mjGEOM_PLANE
    floor.size = (0.3, 0.3, 0.01)
    floor.rgba = (0.3, 0.35, 0.4, 1)
    light = w.add_light()
    light.pos = (0, 0, 1.5)
    light.dir = (0, 0, -1)

    lift = w.add_body()
    lift.name = "lift"
    lift.pos = (0, 0, 0.30)
    j = lift.add_joint()
    j.name = "lift"
    j.type = mujoco.mjtJoint.mjJNT_SLIDE
    j.axis = (0, 0, 1)
    j.range = (-0.2, 0.05)
    j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
    j.damping[0] = 50
    # Assembly +X points down (-Z world), jaws travel along world X.
    R = np.array([[0, 1, 0], [0, 0, -1], [-1, 0, 0]], float)
    c = np.array([0.0, *PARAMS["pinion_axis_mm"]]) * MM
    add_paraflex(spec, lift, -R @ c, R)
    a = spec.add_actuator()
    a.name = "lift"
    a.trntype = mujoco.mjtTrn.mjTRN_JOINT
    a.target = "lift"
    a.set_to_position(kp=2000, kv=0)
    a.ctrlrange = (-0.2, 0.05)
    a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE

    box = w.add_body()
    box.name = "box"
    box.pos = (0, 0, 0.02)
    box.add_freejoint()
    g = box.add_geom()
    g.type = mujoco.mjtGeom.mjGEOM_BOX
    g.size = (0.015, 0.02, 0.02)
    g.mass = 0.05
    g.rgba = (0.8, 0.3, 0.2, 1)
    g.condim = 4
    return spec


def write_scene(path: Path, include: str) -> None:
    path.write_text(f"""<mujoco model="scene_so101_paraflex">
  <include file="{include}"/>
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <global azimuth="160" elevation="-20"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="groundplane" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4" rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="groundplane" texture="groundplane" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <worldbody>
    <light pos="0 0 3.5" dir="0 0 -1" directional="true"/>
    <geom name="floor" size="0 0 0.05" type="plane" material="groundplane"/>
  </worldbody>
</mujoco>
""")


# ----------------------------------------------------------------------------- URDF
def build_urdf(so101_dir: Path, out: Path, p=PARAMS) -> None:
    tree = ET.parse(so101_dir / "so101_new_calib.urdf")
    robot = tree.getroot()
    robot.set("name", "so101_paraflex")
    for mesh in robot.iter("mesh"):
        mesh.set("filename", "assets/so101/" + Path(mesh.get("filename")).name)

    def find(tag, name):
        return next(e for e in robot.findall(tag) if e.get("name") == name)

    robot.remove(find("link", "moving_jaw_so101_v1_link"))
    robot.remove(find("joint", "gripper"))
    for tr in list(robot.findall("transmission")):
        if "gripper" in ET.tostring(tr, encoding="unicode"):
            robot.remove(tr)
    glink = find("link", "gripper_link")
    for el in list(glink):
        if el.tag in ("visual", "collision"):
            robot_mesh = el.find("geometry/mesh").get("filename")
            if any(m in robot_mesh for m in REMOVED_MESHES + ["sts3215_03a_v1"]):
                glink.remove(el)

    f = frames(p)
    t, R = f["base"]
    r = derived_pitch_radius(p)
    q_lo, q_hi = jaw_limits(p)

    def fmt(v):
        return " ".join(f"{x:.6g}" for x in v)

    def mesh_el(parent, kind, mesh, xyz, rpy, material=None):
        e = ET.SubElement(parent, kind)
        ET.SubElement(e, "origin", xyz=fmt(xyz), rpy=fmt(rpy))
        g = ET.SubElement(e, "geometry")
        ET.SubElement(g, "mesh", filename=f"assets/paraflex/{mesh}.stl",
                      scale=fmt([MM] * 3))
        if material and kind == "visual":
            ET.SubElement(e, "material", name=material)
        return e

    def inertial(parent, mass, com, half):
        """Box approximation; good enough for a first model."""
        e = ET.SubElement(parent, "inertial")
        ET.SubElement(e, "origin", xyz=fmt(com), rpy="0 0 0")
        ET.SubElement(e, "mass", value=f"{mass:.6g}")
        hx, hy, hz = half
        ET.SubElement(e, "inertia",
                      ixx=f"{mass * (hy**2 + hz**2) / 3:.6g}", ixy="0", ixz="0",
                      iyy=f"{mass * (hx**2 + hz**2) / 3:.6g}", iyz="0",
                      izz=f"{mass * (hx**2 + hy**2) / 3:.6g}")

    # gripper_link: replace inertial with the ParaFlex base (body + pinion + servo).
    old = glink.find("inertial")
    glink.remove(old)
    m_base = p["mass_body"] + p["mass_pinion"] + p["mass_servo"]
    com = t + R @ (np.array([0.0, *p["pinion_axis_mm"]]) * MM)
    inertial(glink, m_base, com, [0.03, 0.03, 0.03])
    rpy = mat2rpy(R)
    for mesh in ("body", "pinion"):
        mesh_el(glink, "visual", mesh, t, rpy, "paraflex_pla")
        mesh_el(glink, "collision", mesh, t, rpy)

    for side in ("left", "right"):
        jpos, jR = f[side]
        link = ET.SubElement(robot, "link", name=f"paraflex_{side}_jaw_link")
        m = p["mass_carrier"] + p["mass_fin"]
        inertial(link, m, np.array([0.05, 0.03, 0.035]), [0.02, 0.015, 0.015])
        for mesh, mat in (("finger_carrier", "paraflex_pla"), ("soft_fin", "paraflex_tpu")):
            mesh_el(link, "visual", mesh, [0, 0, 0], [0, 0, 0], mat)
            mesh_el(link, "collision", mesh, [0, 0, 0], [0, 0, 0])
        j = ET.SubElement(robot, "joint", name=f"paraflex_{side}_jaw", type="prismatic")
        ET.SubElement(j, "origin", xyz=fmt(t + R @ jpos), rpy=fmt(mat2rpy(R @ jR)))
        ET.SubElement(j, "parent", link="gripper_link")
        ET.SubElement(j, "child", link=f"paraflex_{side}_jaw_link")
        ET.SubElement(j, "axis", xyz="0 1 0")
        # Effort: servo torque limit used by the MJCF actuator / pitch radius.
        ET.SubElement(j, "limit", lower=f"{q_lo:.6g}", upper=f"{q_hi:.6g}",
                      effort=f"{3.35 / r:.4g}", velocity=f"{0.5:.3g}")
        if side == "right":
            ET.SubElement(j, "mimic", joint="paraflex_left_jaw", multiplier="1", offset="0")

    fj = find("joint", "gripper_frame_joint")
    fj.find("origin").set("xyz", fmt(t + R @ (np.array(p["tcp_mm"]) * MM)))
    fj.find("origin").set("rpy", fmt(mat2rpy(R @ np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float))))

    for name, rgba in (("paraflex_pla", "0.85 0.85 0.85 1"), ("paraflex_tpu", "0.15 0.55 0.85 1")):
        mat = ET.SubElement(robot, "material", name=name)
        ET.SubElement(mat, "color", rgba=rgba)

    ET.indent(tree, space="  ")
    header = (f"<?xml version=\"1.0\"?>\n<!-- Generated by simulation/tools/build_models.py from "
              f"TheRobotStudio/SO-ARM100@{SO101_REV} Simulation/SO101/so101_new_calib.urdf "
              f"(Apache-2.0); stock gripper replaced by ParaFlex. "
              f"Joint q = opening per jaw [m] (0 = fin tips touching); servo angle "
              f"from the closed end = (q - {q_lo:.5f}) / {r:.5f}. -->\n")
    out.write_text(header + ET.tostring(robot, encoding="unicode") + "\n")


# ----------------------------------------------------------------------------- main
def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--so101", type=Path,
                    default=ROOT / "references/SO-ARM100/Simulation/SO101",
                    help="upstream Simulation/SO101 directory")
    ap.add_argument("--calibration", type=Path,
                    help="LeRobot follower calibration JSON; overrides gripper_range_ticks")
    args = ap.parse_args()

    if args.calibration:
        g = json.loads(args.calibration.read_text())["gripper"]
        PARAMS["gripper_range_ticks"] = [g["range_min"], g["range_max"]]
    if PARAMS["mount_R"] is None:
        PARAMS["mount_R"] = mount_rotation(args.so101 / "so101_new_calib.xml")
    q_lo, q_hi = jaw_limits()
    print(f"gripper: servo {servo_range():.3f} rad ({PARAMS['gripper_range_ticks']} ticks), "
          f"jaw {q_lo*1e3:.2f}..{q_hi*1e3:.2f} mm, effective pinion radius "
          f"{derived_pitch_radius()*1e3:.2f} mm (gear: "
          f"{PARAMS['pinion_pitch_radius']*1e3:.2f} mm), fin-tip gap "
          f"{2*q_lo*1e3:.1f}..{2*q_hi*1e3:.1f} mm")

    dst = SIM / "assets/so101"
    dst.mkdir(parents=True, exist_ok=True)
    for m in SO101_MESHES:
        shutil.copy2(args.so101 / "assets" / f"{m}.stl", dst / f"{m}.stl")
    shutil.copy2(args.so101.parents[1] / "LICENSE", dst / "LICENSE")

    header = (f"<!-- Generated by simulation/tools/build_models.py from "
              f"TheRobotStudio/SO-ARM100@{SO101_REV} (Apache-2.0); do not edit by hand. -->\n")
    arm = build_arm_mjcf(args.so101)
    arm.compile()
    (SIM / "so101_paraflex.xml").write_text(header + arm.to_xml())
    write_scene(SIM / "scene_so101_paraflex.xml", "so101_paraflex.xml")

    test = build_test_mjcf()
    test.compile()
    (SIM / "paraflex_gripper_test.xml").write_text(header + test.to_xml())

    build_urdf(args.so101, SIM / "so101_paraflex.urdf")
    for f in ("so101_paraflex.xml", "scene_so101_paraflex.xml",
              "paraflex_gripper_test.xml", "so101_paraflex.urdf"):
        print("wrote", (SIM / f).relative_to(ROOT))


if __name__ == "__main__":
    main()
