"""Export the raspberry pick-and-place for rendering in Blender.

    python simulation/tools/export_animation.py [--out simulation/export/raspberry] [--fps 60]

Runs the same scripted pick and place as make_video.py (no renderer needed),
and writes, per frame:

* the pose of every visual geom (arm, ParaFlex parts, plates, raspberry core and
  drupelets), as the pose of the *original STL frame*, so you can attach the
  untouched STLs or your own high-fidelity meshes of the same parts;
* the two soft fins as a rig: the pose of every Fin Ray body the MuJoCo skin
  is bound to (the bones), plus the whole, watertight soft_fin.stl (root
  included) with each vertex's bone weights taken from the skin. Blender's
  Armature modifier then bends the fin exactly like MuJoCo's skin does;
* the deformed skin vertices as PC2 point caches, as a reference;
* the wrist camera pose.

Files in --out: manifest.json, animation.npz, <skin>.pc2. Load them with
tools/import_mujoco_animation.py inside Blender. Needs: pip install mujoco numpy.

Geoms in groups 3-5 (collision shapes, helpers) are not exported, nor the
hand-cut fin root mesh, which the full fin replaces.
"""
from __future__ import annotations

import argparse
import json
import struct
from pathlib import Path

import mujoco
import numpy as np

import fin_ray
import make_video as mv

SIM = mv.SIM
VISUAL_GROUPS = (0, 1, 2)
FIN_STL = SIM / "assets/paraflex/soft_fin.stl"
SKIP_MESHES = {f"paraflex_{fin_ray.ROOT_MESH}"}   # replaced by the full fin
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
        if gtype == MESH and name_of(m, mujoco.mjtObj.mjOBJ_MESH, m.geom_dataid[g]) in SKIP_MESHES:
            continue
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


def fin_rig(m: mujoco.MjModel, s: int, verts: np.ndarray, faces: np.ndarray):
    """Bones and per-vertex weights of skin s, transferred onto the full fin mesh.

    verts (m) and faces are the welded soft_fin.stl in the skin's frame. Every
    skin vertex lies on a vertex of it; the vertices the skin leaves out (the
    root inside the holder) get weight 1 on the bone of the jaw body.
    """
    a, nb = m.skin_boneadr[s], m.skin_bonenum[s]
    va, nv = m.skin_vertadr[s], m.skin_vertnum[s]
    sv = m.skin_vert[va:va + nv]
    w_skin = np.zeros((nv, nb))
    for k, b in enumerate(range(a, a + nb)):
        ia, n = m.skin_bonevertadr[b], m.skin_bonevertnum[b]
        w_skin[m.skin_bonevertid[ia:ia + n], k] = m.skin_bonevertweight[ia:ia + n]
    # Skin vertex -> mesh vertex at the same rest position (split copies of a
    # vertex carry the same weights).
    dist = np.linalg.norm(verts[:, None] - sv[None], axis=2)
    nearest = dist.argmin(axis=0)
    if dist[nearest, np.arange(nv)].max() > 1e-5:
        raise ValueError(f"skin {s}: vertices off {FIN_STL.name}; rerun build_models.py")
    skin_index = np.full(len(verts), -1)
    skin_index[nearest] = np.arange(nv)
    bodies = m.skin_bonebodyid[a:a + nb]
    jaw = np.flatnonzero(np.all(m.skin_bonebindpos[a:a + nb] == 0, axis=1))
    weights = np.zeros((len(verts), nb), np.float32)
    weights[skin_index >= 0] = w_skin[skin_index[skin_index >= 0]]
    weights[skin_index < 0, jaw[0]] = 1.0
    bones = [{"name": name_of(m, mujoco.mjtObj.mjOBJ_BODY, int(b)),
              "bindpos": [float(x) for x in m.skin_bonebindpos[a + k]]}
             for k, b in enumerate(bodies)]
    return bones, bodies, m.skin_bonebindquat[a:a + nb].copy(), weights, skin_index


def weld(tri: np.ndarray):
    """Shared vertices (one per position) and faces of an STL's triangles."""
    key = np.round(tri.reshape(-1, 3), 4)
    verts, inv = np.unique(key, axis=0, return_inverse=True)
    return verts, inv.reshape(-1, 3)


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
    fin_v, fin_f = weld(fin_ray.load_stl(FIN_STL))
    fin_v = fin_v * fin_ray.MM
    rigs = [fin_rig(m, s, fin_v, fin_f) for s in range(m.nskin)]

    steps = round(1 / args.fps / m.opt.timestep)
    nframes = int(keys[-1][0] * args.fps)
    pos = np.zeros((nframes, len(geoms), 3))
    quat = np.zeros((nframes, len(geoms), 4))
    cam_pos, cam_quat = np.zeros((nframes, 3)), np.zeros((nframes, 4))
    bone_pos = [np.zeros((nframes, len(r[1]), 3)) for r in rigs]
    bone_quat = [np.zeros((nframes, len(r[1]), 4)) for r in rigs]
    qb = np.zeros(4)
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
        for r, (_, bodies, bindquat, _, _) in enumerate(rigs):
            for k, b in enumerate(bodies):
                # MuJoCo skinning: x = xpos + xmat * bindquat^-1 * (v - bindpos).
                # Fold bindquat^-1 into the bone's rotation; bindpos is its rest.
                mujoco.mju_negQuat(qb, bindquat[k])
                mujoco.mju_mulQuat(q, d.xquat[b], qb)
                bone_pos[r][f, k], bone_quat[r][f, k] = d.xpos[b], q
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
        bones, _, _, weights, skin_index = rigs[s]
        arrays.update({f"{name}_rest": fin_v, f"{name}_rest_faces": fin_f,
                       f"{name}_weights": weights, f"{name}_skin_index": skin_index,
                       f"{name}_bone_pos": bone_pos[s], f"{name}_bone_quat": bone_quat[s]})
        mat = m.skin_matid[s]
        skin_info.append({"name": name, "points": int(v.shape[1]), "pc2": f"{name}.pc2",
                          "faces": f"{name}_faces", "bones": bones,
                          "mesh_file": str(FIN_STL.relative_to(SIM)),
                          "material": name_of(m, mujoco.mjtObj.mjOBJ_MATERIAL, mat) if mat >= 0 else None,
                          "rgba": [float(x) for x in (m.mat_rgba[mat] if mat >= 0 else m.skin_rgba[s])]})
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
