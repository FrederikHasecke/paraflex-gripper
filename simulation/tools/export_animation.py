"""Export the raspberry pick-and-place for rendering in Blender.

    python simulation/tools/export_animation.py [--out simulation/export/raspberry] [--fps 60]

Runs the same scripted pick and place as make_video.py (no renderer needed),
and writes, per frame:

* the pose of every visual geom (arm, ParaFlex parts, plates, raspberry core and
  drupelets), as the pose of the *original STL frame*, so you can attach the
  untouched STLs or your own high-fidelity meshes of the same parts;
* the deformed vertices of the two soft fins (MuJoCo skins), as PC2 point caches;
* the wrist camera pose.

Files in --out: manifest.json, animation.npz, <skin>.pc2. Load them with
tools/import_mujoco_animation.py inside Blender. Needs: pip install mujoco numpy.

Geoms in groups 3-5 (collision shapes, helpers) are not exported.
"""
from __future__ import annotations

import argparse
import json
import struct
from pathlib import Path

import mujoco
import numpy as np

import make_video as mv

SIM = mv.SIM
VISUAL_GROUPS = (0, 1, 2)
MESH = mujoco.mjtGeom.mjGEOM_MESH
GEOM_NAMES = {
    mujoco.mjtGeom.mjGEOM_PLANE: "plane", mujoco.mjtGeom.mjGEOM_SPHERE: "sphere",
    mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule", mujoco.mjtGeom.mjGEOM_ELLIPSOID: "ellipsoid",
    mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder", mujoco.mjtGeom.mjGEOM_BOX: "box",
    MESH: "mesh",
}


def name_of(m, kind, i):
    return mujoco.mj_id2name(m, kind, i)


def write_pc2(path: Path, verts: np.ndarray, fps: float) -> None:
    """verts: (frames, points, 3) float32 in Blender's axes (here the same as MuJoCo's)."""
    f, n, _ = verts.shape
    with open(path, "wb") as fh:
        fh.write(b"POINTCACHE2\0" + struct.pack("<iiffi", 1, n, 1.0, 1.0, f))
        fh.write(np.ascontiguousarray(verts, dtype="<f4").tobytes())


def visual_geoms(m: mujoco.MjModel, spec: mujoco.MjSpec):
    """Manifest entries for the geoms to export, with unique names."""
    out, used = [], set()
    for g in range(m.ngeom):
        if m.geom_group[g] not in VISUAL_GROUPS:
            continue
        mat = m.geom_matid[g]
        rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
        if rgba[3] == 0:
            continue
        body = name_of(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g])
        gtype = int(m.geom_type[g])
        e = {"id": g, "type": GEOM_NAMES[gtype], "body": body, "rgba": [float(x) for x in rgba],
             "material": name_of(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat) if mat >= 0 else None,
             "size": [float(x) for x in m.geom_size[g]]}
        base = name_of(m, mujoco.mjtObj.mjOBJ_GEOM, g)
        if gtype == MESH:
            mi = int(m.geom_dataid[g])
            mname = name_of(m, mujoco.mjtObj.mjOBJ_MESH, mi)
            base = base or f"{body}_{mname}"
            e["mesh"] = mname
            e["mesh_file"] = str(Path(spec.meshdir) / spec.mesh(mname).file)
            e["mesh_scale"] = [float(x) for x in m.mesh_scale[mi]]
            # MuJoCo recentres meshes: stored vertices = R^T (stl - pos).
            R = np.zeros(9)
            mujoco.mju_quat2Mat(R, m.mesh_quat[mi])
            e["_R"], e["_p"] = R.reshape(3, 3), m.mesh_pos[mi].copy()
        base = base or f"{body}_{e['type']}{g}"
        name, k = base, 1
        while name in used:
            name, k = f"{base}.{k:03d}", k + 1
        used.add(name)
        e["name"] = name
        out.append(e)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=SIM / "export" / "raspberry")
    ap.add_argument("--fps", type=int, default=60)
    args = ap.parse_args()

    m, d, arm, keys, act, grip = mv.setup_scene()
    spec = mujoco.MjSpec.from_file(str(SIM / "scene_raspberry.xml"))
    geoms = visual_geoms(m, spec)
    gid = np.array([e["id"] for e in geoms])
    comp = [("_R" in e) for e in geoms]

    # A scene is only needed to evaluate the skins; no OpenGL context is created.
    scn = mujoco.MjvScene(m, maxgeom=1000)
    opt = mujoco.MjvOption()
    opt.skingroup[:] = 1
    vcam = mujoco.MjvCamera()
    cam_id = m.camera("wrist_cam").id
    skins = [name_of(m, mujoco.mjtObj.mjOBJ_SKIN, s) for s in range(m.nskin)]
    skin_v = {s: [] for s in skins}

    steps = round(1 / args.fps / m.opt.timestep)
    nframes = int(keys[-1][0] * args.fps)
    pos = np.zeros((nframes, len(geoms), 3))
    quat = np.zeros((nframes, len(geoms), 4))
    cam_pos, cam_quat = np.zeros((nframes, 3)), np.zeros((nframes, 4))
    q = np.zeros(4)
    for f in range(nframes):
        for _ in range(steps):
            qa, g = mv.target(keys, d.time)
            d.ctrl[act], d.ctrl[grip] = qa, g
            mujoco.mj_step(m, d)
        for i, e in enumerate(geoms):
            p, R = d.geom_xpos[e["id"]], d.geom_xmat[e["id"]].reshape(3, 3)
            if comp[i]:   # pose of the original STL frame: T_geom * inv(T_mesh)
                R = R @ e["_R"].T
                p = p - R @ e["_p"]
            pos[f, i] = p
            mujoco.mju_mat2Quat(q, R.ravel())
            quat[f, i] = q
        cam_pos[f] = d.cam_xpos[cam_id]
        mujoco.mju_mat2Quat(q, d.cam_xmat[cam_id])
        cam_quat[f] = q
        mujoco.mjv_updateScene(m, d, opt, None, vcam, mujoco.mjtCatBit.mjCAT_ALL, scn)
        for s, name in enumerate(skins):
            a, n = scn.skinvertadr[s], scn.skinvertnum[s]
            skin_v[name].append(np.array(scn.skinvert[a * 3:(a + n) * 3]).reshape(n, 3))

    args.out.mkdir(parents=True, exist_ok=True)
    arrays = {"pos": pos, "quat": quat, "cam_pos": cam_pos, "cam_quat": cam_quat}
    skin_info = []
    for s, name in enumerate(skins):
        v = np.array(skin_v[name])
        write_pc2(args.out / f"{name}.pc2", v, args.fps)
        fa, fn = m.skin_faceadr[s], m.skin_facenum[s]
        arrays[f"{name}_faces"] = m.skin_face[fa:fa + fn].copy()
        mat = m.skin_matid[s]
        skin_info.append({"name": name, "points": int(v.shape[1]), "pc2": f"{name}.pc2",
                          "faces": f"{name}_faces",
                          "material": name_of(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat) if mat >= 0 else None,
                          "rgba": [float(x) for x in (m.mat_rgba[mat] if mat >= 0 else m.skin_rgba[s])]})
    # Rest-pose vertices of the first frame, for building the Blender mesh.
    np.savez_compressed(args.out / "animation.npz", **arrays)
    for e in geoms:
        e.pop("_R", None), e.pop("_p", None)
    manifest = {
        "fps": args.fps, "frames": nframes, "units": "m", "up": "Z",
        "sim_dir": str(SIM), "geoms": geoms, "skins": skin_info,
        "camera": {"name": "wrist_cam", "fovy_deg": float(m.cam_fovy[cam_id]),
                   "resolution": [int(x) for x in m.cam_resolution[cam_id]]},
    }
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    static = int((np.ptp(pos, axis=0).max(axis=1) < 1e-9).sum())
    print(f"wrote {args.out}: {nframes} frames at {args.fps} fps, {len(geoms)} geoms "
          f"({static} static), {len(skins)} skins")


if __name__ == "__main__":
    main()
