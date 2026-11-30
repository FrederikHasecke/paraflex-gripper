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

import fin_ray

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
    camera=None,             # filled in by camera_pose()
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
    # Which end of the calibrated range is open. LeRobot reports the gripper as
    # 0..100 % of this range; True = 100 % is open (confirmed 2026-11-21).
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
    mass_camera_mount=0.020,  # upstream SO-101 camera model values
    mass_camera=0.015,
    # --- Contact ----------------------------------------------------------------
    # Maximum squeeze force between the fins [N], measured by closing the
    # gripper on a kitchen scale: 600-900 g = 5.9-8.8 N (2026-11-21). Far below
    # what the STS3215 could push (~290 N here): the compliant fins and the
    # gripper current limit cap it. The actuator torque is limited to match.
    grip_force_n=7.4,
    # ESTIMATE. No upstream model has soft-fin values: XLeRobot's MuJoCo model
    # uses 1.0 on rigid jaws, its ManiSkill model 2.0 (tuned for grasp success).
    fin_friction=[1.0, 0.02, 0.001],
    # Fin compliance: a Fin Ray linkage built from soft_fin.stl by fin_ray.py
    # (front and back wall as sprung hinge chains, ribs as pinned links). The
    # root is clamped up to the holder exit; every fin_rib_stride-th rib is
    # modelled and carries the stiffness of the ribs it stands for.
    fin_holder_x_mm=44.0,
    fin_rib_stride=2,
    # Effective Young's modulus of the printed TPU 95A walls [MPa]. ESTIMATE,
    # fitted to a video of the real gripper closing at 0 % on a fixed 38 mm
    # cylinder (2026-11-25): at the stall the holders were 3.0 +- 0.1 mm per
    # jaw from "fin tips touching", read from the fin screws (scale from their
    # CAD spacing), with the cylinder axis about 61 mm along the finger axis.
    # The sim reaches 3.0 mm at 7 MPa. The fit spans ~4.5-10 MPa over the
    # cylinder position (60.8 +- 1 mm) and the grip force (5.9-8.8 N), so it
    # is only as good as grip_force_n. Datasheet TPU 95A: ~25-60 MPa.
    fin_E_mpa=7.0,
    fin_damping_time=0.004,   # s, joint damping = stiffness x this
    fin_dt_ref=0.002,         # s, largest timestep the fin hinges must handle
    fin_solref=[0.005, 1.0],
    fin_solimp=[0.95, 0.99, 0.001, 0.5, 2.0],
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
PARAFLEX_MESHES = ["body", "pinion", "finger_carrier", "soft_fin", "camera_mount"]
# Colours of the printed parts, as printed: white PLA, orange TPU fins.
PLA_RGBA = (0.93, 0.93, 0.91, 1.0)
TPU_RGBA = (1.0, 0.42, 0.05, 1.0)
CAMERA_MESH = "wrist_camera_so101_v1"   # 32x32 UVC module, upstream, metres
# --- Gripper servo ------------------------------------------------------------
# The upstream STS3215 mesh (metres), placed by servo_pose.json, which
# export_meshes.py fits from the Blender object 'sts3215_03a_v1'.
SERVO_MESH = "sts3215_03a_v1"
# Output shaft in the servo mesh frame (mm): point on the horn face and axis.
# From the upstream model: the shoulder_pan joint sits 12.5 mm along x and
# 18.7 mm along z from the base servo's mesh origin.
SERVO_SHAFT_MM = ([12.5, 0.0, 18.7], [0.0, 0.0, 1.0])
# --- Wrist camera -------------------------------------------------------------
# The lens pose comes from simulation/assets/paraflex/camera.json if it exists
# (exported from the Blender camera 'paraflex_wrist_camera', or edited by hand).
# Otherwise the upstream camera is placed on the mount as in
# so101_new_calib_camera.xml, using camera_mount_pose.json from the exporter.
CAMERA_DEFAULTS = dict(
    fovy_deg=70.0,            # ESTIMATE: vertical field of view of your lens
    resolution=[640, 480],
    # Front of the lens in the camera-module mesh frame (OpenCV-style:
    # z = optical axis, x = image right, y = image down), measured on the mesh.
    lens_in_module_mm=[0.0, 0.0, 26.3],
)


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


SERVO_FRICTIONLOSS = 0.052  # N*m, STS3215 value from the upstream SO-101 model


def grip_torque_limit(p=PARAMS) -> float:
    """Servo torque cap [N*m] that gives grip_force_n between the fins.

    The pinion drives both racks, so torque = r * (F_left + F_right) = 2 r F.
    """
    return 2 * derived_pitch_radius(p) * p["grip_force_n"]


def module_rotation(forward, up) -> np.ndarray:
    """Camera-module (OpenCV) frame from a viewing direction and image up."""
    z = np.asarray(forward, float)
    z /= np.linalg.norm(z)
    y = -(np.asarray(up, float) - np.dot(up, z) * z)
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])


def camera_pose(so101_dir: Path) -> dict:
    """Lens pose in the assembly frame (mm) plus field of view and resolution."""
    cam = dict(CAMERA_DEFAULTS)
    lens_off = np.array(cam["lens_in_module_mm"])
    override = SIM / "assets/paraflex/camera.json"
    if override.exists():
        j = json.loads(override.read_text())
        Rm = module_rotation(j["forward"], j["up"])
        lens = np.array(j["pos_mm"], float)
        cam.update(fovy_deg=j.get("fovy_deg", cam["fovy_deg"]),
                   resolution=j.get("resolution", cam["resolution"]),
                   source=str(override.relative_to(SIM.parent)))
    else:
        mp = json.loads((SIM / "assets/paraflex/camera_mount_pose.json").read_text())
        Rb, tb = np.array(mp["R"]), np.array(mp["t_mm"])
        m = mujoco.MjModel.from_xml_path(str(so101_dir / "so101_new_calib_camera.xml"))
        b = m.body("wrist_camera")
        assert m.body_parentid[b.id] == m.body("wrist_camera_mount").id
        Rmc = np.zeros(9)
        mujoco.mju_quat2Mat(Rmc, m.body_quat[b.id])
        Rm = Rb @ Rmc.reshape(3, 3)
        lens = Rb @ (m.body_pos[b.id] / MM) + tb + Rm @ lens_off
        cam["source"] = "upstream camera on the mount (so101_new_calib_camera.xml)"
    cam["lens_mm"] = lens
    cam["module_R"] = Rm
    cam["module_pos_mm"] = lens - Rm @ lens_off
    # MuJoCo camera: looks along -Z, image up = +Y, image right = +X.
    cam["mj_R"] = np.column_stack([Rm[:, 0], -Rm[:, 1], -Rm[:, 2]])
    return cam


def servo_pose() -> tuple[np.ndarray, np.ndarray]:
    """(R, t_mm): servo mesh frame (mm) -> assembly frame, from servo_pose.json."""
    j = json.loads((SIM / "assets/paraflex/servo_pose.json").read_text())
    return np.array(j["R"], float), np.array(j["t_mm"], float)


def servo_shaft() -> tuple[np.ndarray, np.ndarray]:
    """Servo horn face centre (mm) and shaft direction in the assembly frame."""
    R, t = servo_pose()
    point, axis = (np.array(v, float) for v in SERVO_SHAFT_MM)
    return R @ point + t, R @ axis


def servo_alignment(p=PARAMS) -> tuple[float, float]:
    """Distance (mm) and angle (deg) of the servo shaft from the pinion axis."""
    point, axis = servo_shaft()
    c = np.array([0.0, *p["pinion_axis_mm"]])
    d = point - c
    off = np.linalg.norm(d - d[0] * np.array([1.0, 0, 0]))
    return float(off), math.degrees(math.acos(min(1.0, abs(axis[0]))))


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
def fin_params(p=PARAMS) -> fin_ray.FinParams:
    return fin_ray.FinParams(
        E=p["fin_E_mpa"] * 1e6, mass=p["mass_fin"], damping_time=p["fin_damping_time"],
        dt_ref=p["fin_dt_ref"], friction=tuple(p["fin_friction"]),
        solref=tuple(p["fin_solref"]), solimp=tuple(p["fin_solimp"]))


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

    # Base: body + pinion (static visual) + servo, fixed to the parent.
    for mesh, mass in (("body", p["mass_body"]), ("pinion", p["mass_pinion"])):
        mesh_geom(parent, mesh, pos_=pos, quat=q_base, visual=True, material="paraflex_pla")
        mesh_geom(parent, mesh, pos_=pos, quat=q_base, visual=False, mass=mass,
                  material="paraflex_pla", name=f"paraflex_{mesh}_collision")
    Rs, ts = servo_pose()
    for visual in (True, False):
        g = mesh_geom(parent, "servo", pos_=np.asarray(pos) + R @ (ts * MM),
                      quat=mat2quat(R @ Rs), visual=visual, mass=p["mass_servo"],
                      material="paraflex_dark",
                      name=None if visual else "paraflex_servo_collision")

    # Wrist camera: mount, camera module and the MuJoCo camera at the lens.
    mesh_geom(parent, "camera_mount", pos_=pos, quat=q_base, visual=True,
              material="paraflex_pla")
    mesh_geom(parent, "camera_mount", pos_=pos, quat=q_base, visual=False,
              mass=p["mass_camera_mount"], material="paraflex_pla",
              name="paraflex_camera_mount_collision")
    cam = p["camera"]
    mod_pos = np.asarray(pos) + R @ (cam["module_pos_mm"] * MM)
    mod_quat = mat2quat(R @ cam["module_R"])
    for visual in (True, False):
        g = parent.add_geom()
        g.type = mujoco.mjtGeom.mjGEOM_MESH
        g.meshname = "paraflex_camera_module"
        g.pos, g.quat = mod_pos, mod_quat
        g.material = "paraflex_dark"
        if visual:
            g.contype = g.conaffinity = 0
            g.group, g.density = 2, 0
        else:
            g.name = prefix + "paraflex_camera_module_collision"
            g.group, g.mass = 3, p["mass_camera"]
    c = parent.add_camera()
    c.name = prefix + "wrist_cam"
    c.pos = np.asarray(pos) + R @ (cam["lens_mm"] * MM)
    c.quat = mat2quat(R @ cam["mj_R"])
    c.fovy = cam["fovy_deg"]
    c.resolution = cam["resolution"]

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
            # Damping scaled with the torque cap so the no-load speed stays the
            # servo's (3.35 / 0.60 = 5.6 rad/s): the current limit caps the
            # squeeze force, not how fast the jaws move.
            j.damping[0] = 0.60 * grip_torque_limit(p) / 3.35 / r**2
            j.frictionloss = SERVO_FRICTIONLOSS / r
        else:
            j.armature = 0.01
            j.damping[0] = 0.1
        mesh_geom(body, "finger_carrier", visual=True, material="paraflex_pla")
        g = mesh_geom(body, "finger_carrier", visual=False, mass=p["mass_carrier"],
                      material="paraflex_pla", name=f"paraflex_{side}_carrier_collision")
        g.contype, g.conaffinity = fin_ray.CARRIER_BITS
        # Soft fin: Fin Ray linkage, skinned with the fin mesh.
        lay, skin = fin_model(p)
        fin_ray.add_fin(spec, body, side, prefix, lay, fin_params(p), "paraflex_tpu", skin[:3])

    eq = spec.add_equality()
    eq.name = prefix + "paraflex_jaw_coupling"
    eq.type = mujoco.mjtEq.mjEQ_JOINT
    eq.name1 = f"{prefix}paraflex_right_jaw"
    eq.name2 = f"{prefix}paraflex_left_jaw"
    eq.data[:5] = (0, 1, 0, 0, 0)
    eq.solref = (0.002, 1.0)

    # Collision filtering (contype/conaffinity bits, see fin_ray.py): carriers
    # never touch each other or the opposite fin; the fins do touch each other
    # (they press together at 0 % with nothing in between).

    # Position actuator in servo radians measured from the closed end of the
    # calibrated range: ctrl = (q - q_lo) / r. Force on the jaw = torque / r.
    # Its torque is capped so the squeeze force matches grip_force_n.
    kp = 998.22
    a = spec.add_actuator()
    a.name = prefix + "gripper"
    a.trntype = mujoco.mjtTrn.mjTRN_JOINT
    a.target = f"{prefix}paraflex_left_jaw"
    a.gear[0] = 1.0 / r
    a.set_to_position(kp=kp, kv=2.731)
    a.biasprm[0] = kp * q_lo / r
    a.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
    tau = grip_torque_limit(p)
    a.forcerange = (-tau, tau)
    a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
    a.ctrlrange = (0.0, servo_range(p))


_FIN = {}


def fin_model(p=PARAMS):
    """Fin Ray layout and skin binding from soft_fin.stl (computed once)."""
    key = (p["fin_holder_x_mm"], p["fin_rib_stride"])
    if key not in _FIN:
        stl = SIM / "assets/paraflex/soft_fin.stl"
        lay = fin_ray.layout(stl, p["pinion_axis_mm"][1], *key)
        _FIN[key] = (lay, fin_ray.skin_binding(lay, stl))
    return _FIN[key]


def add_paraflex_assets(spec: mujoco.MjSpec) -> None:
    lay, skin = fin_model()
    fin_ray.add_fin_assets(spec, lay, skin[3])
    for m in PARAFLEX_MESHES:
        if m == "soft_fin":   # MJCF: the fin is a skin on the Fin Ray linkage
            continue
        mesh = spec.add_mesh()
        mesh.name = "paraflex_" + m
        mesh.file = f"paraflex/{m}.stl"
        mesh.scale = (MM, MM, MM)
    for name, stl in (("camera_module", CAMERA_MESH), ("servo", SERVO_MESH)):
        mesh = spec.add_mesh()
        mesh.name = "paraflex_" + name
        mesh.file = f"so101/{stl}.stl"    # already in metres
    for name, rgba in (("paraflex_pla", PLA_RGBA),
                       ("paraflex_tpu", TPU_RGBA),
                       ("paraflex_dark", (0.1, 0.1, 0.1, 1))):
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
    # The arm's bodies use childclass "so101_new_calib". Its joint defaults
    # (frictionloss 0.1, damping 1, armature 0.005) are applied to every joint
    # add_paraflex() creates under it, and would also apply on reload of the
    # XML. Reset values ParaFlex left at that class default to zero, and give
    # the joints their own class, so the arm matches the standalone test rig.
    arm_joint = spec.find_default("so101_new_calib").joint
    paraflex_class = spec.add_default("paraflex", spec.default)
    for j in spec.joints:
        if not j.name.startswith("paraflex_"):
            continue
        if j.frictionloss == arm_joint.frictionloss:
            j.frictionloss = 0.0
        if j.damping[0] == arm_joint.damping[0]:
            j.damping[0] = 0.0
        if j.armature == arm_joint.armature:
            j.armature = 0.0
        j.classname = paraflex_class
    # gripper_link keeps an explicit <inertial>; replace the stock values with
    # those of the ParaFlex base geoms (body + pinion + servo + camera).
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
    m_base = (p["mass_body"] + p["mass_pinion"] + p["mass_servo"]
              + p["mass_camera_mount"] + p["mass_camera"])
    com = t + R @ (np.array([0.0, *p["pinion_axis_mm"]]) * MM)
    inertial(glink, m_base, com, [0.03, 0.03, 0.03])
    rpy = mat2rpy(R)
    for mesh in ("body", "pinion", "camera_mount"):
        mesh_el(glink, "visual", mesh, t, rpy, "paraflex_pla")
        mesh_el(glink, "collision", mesh, t, rpy)
    Rs, ts = servo_pose()
    for kind in ("visual", "collision"):
        e = ET.SubElement(glink, kind)
        ET.SubElement(e, "origin", xyz=fmt(t + R @ (ts * MM)), rpy=fmt(mat2rpy(R @ Rs)))
        ET.SubElement(ET.SubElement(e, "geometry"), "mesh",
                      filename=f"assets/so101/{SERVO_MESH}.stl")
        if kind == "visual":
            ET.SubElement(e, "material", name="paraflex_dark")
    cam = p["camera"]
    for kind in ("visual", "collision"):
        e = ET.SubElement(glink, kind)
        ET.SubElement(e, "origin", xyz=fmt(t + R @ (cam["module_pos_mm"] * MM)),
                      rpy=fmt(mat2rpy(R @ cam["module_R"])))
        ET.SubElement(ET.SubElement(e, "geometry"), "mesh",
                      filename=f"assets/so101/{CAMERA_MESH}.stl")
    # Optical frame at the lens front, OpenCV / ROS optical convention:
    # z = viewing direction, x = image right, y = image down.
    ET.SubElement(robot, "link", name="paraflex_wrist_camera_optical_frame")
    cj = ET.SubElement(robot, "joint", name="paraflex_wrist_camera_joint", type="fixed")
    ET.SubElement(cj, "origin", xyz=fmt(t + R @ (cam["lens_mm"] * MM)),
                  rpy=fmt(mat2rpy(R @ cam["module_R"])))
    ET.SubElement(cj, "parent", link="gripper_link")
    ET.SubElement(cj, "child", link="paraflex_wrist_camera_optical_frame")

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
        # Effort: the MJCF torque cap / radius = 2 x grip_force_n.
        # Velocity: servo no-load speed (3.35 / 0.60 rad/s) x radius.
        ET.SubElement(j, "limit", lower=f"{q_lo:.6g}", upper=f"{q_hi:.6g}",
                      effort=f"{grip_torque_limit(p) / r:.4g}",
                      velocity=f"{3.35 / 0.60 * r:.3g}")
        if side == "right":
            ET.SubElement(j, "mimic", joint="paraflex_left_jaw", multiplier="1", offset="0")

    fj = find("joint", "gripper_frame_joint")
    fj.find("origin").set("xyz", fmt(t + R @ (np.array(p["tcp_mm"]) * MM)))
    fj.find("origin").set("rpy", fmt(mat2rpy(R @ np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float))))

    for name, rgba in (("paraflex_pla", fmt(PLA_RGBA)), ("paraflex_tpu", fmt(TPU_RGBA)),
                       ("paraflex_dark", fmt((0.1, 0.1, 0.1, 1)))):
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
    cam = PARAMS["camera"] = camera_pose(args.so101)
    (SIM / "assets/paraflex/camera_default.json").write_text(json.dumps({
        "_comment": "Generated by build_models.py: the camera pose in use, in the "
                    "assembly frame (mm). Copy to camera.json to edit by hand.",
        "pos_mm": np.round(cam["lens_mm"], 4).tolist(),
        "forward": np.round(cam["module_R"][:, 2], 6).tolist(),
        "up": np.round(-cam["module_R"][:, 1], 6).tolist(),
        "fovy_deg": cam["fovy_deg"],
        "resolution": cam["resolution"],
    }, indent=2) + "\n")
    fwd = cam["module_R"][:, 2]
    print(f"wrist camera: lens at {np.round(cam['lens_mm'], 2)} mm, looking "
          f"{math.degrees(math.asin(-fwd[2])):.1f} deg below the finger axis, fovy "
          f"{cam['fovy_deg']:.1f} deg, {cam['resolution'][0]}x{cam['resolution'][1]}; "
          f"from {cam['source']}")
    off, ang = servo_alignment()
    horn, _ = servo_shaft()
    print(f"servo: shaft {off:.2f} mm / {ang:.2f} deg from the pinion axis, horn face "
          f"at x = {horn[0]:.2f} mm" + ("  WARNING: check the servo in the .blend"
                                         if off > 0.5 or ang > 1.0 else ""))
    q_lo, q_hi = jaw_limits()
    print(f"gripper: servo {servo_range():.3f} rad ({PARAMS['gripper_range_ticks']} ticks), "
          f"jaw {q_lo*1e3:.2f}..{q_hi*1e3:.2f} mm, effective pinion radius "
          f"{derived_pitch_radius()*1e3:.2f} mm (gear: "
          f"{PARAMS['pinion_pitch_radius']*1e3:.2f} mm), fin-tip gap "
          f"{2*q_lo*1e3:.1f}..{2*q_hi*1e3:.1f} mm, grip force "
          f"{PARAMS['grip_force_n']:.1f} N (torque cap {grip_torque_limit():.3f} N*m)")

    dst = SIM / "assets/so101"
    dst.mkdir(parents=True, exist_ok=True)
    for m in [*SO101_MESHES, CAMERA_MESH]:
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
