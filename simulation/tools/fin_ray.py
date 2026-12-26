"""Fin Ray soft-fin model for the ParaFlex MJCF, built from soft_fin.stl.

The printed fin is a Fin Ray structure: a thin front wall (the gripping face),
a thicker back wall, both joined at the tip, and slanted ribs between them.
This module rebuilds that structure as a planar linkage in the jaw's XY plane
(the fin bends about the jaw's Z axis, its width direction):

  root        the part in the holder (up to the first rib outside it) is
              rigid with the jaw, so the fin never leaves its holder
  front wall  chain of hinged segments from the holder exit to the tip pad,
              rotational springs from beam theory (k = E I / l), plus one
              axial spring for the whole wall's stretch (E A / L)
  tip block   the thick tip pad, hinged at the front-face step, rigid
  back wall   second sprung hinge chain with its own stretch spring, welded
              into the tip block
  ribs        clamped to both walls: two rigid halves with 6 E I / L springs
              at the walls, pinned together at mid-length (the inflection
              point of a clamped-clamped rib in shear)

Pressing the front face pulls the tip toward the object, as on the real fin.
Contact uses convex hulls of the same wall regions (front and back wall
segments, tip block, root block). What you see is the original fin mesh: the
rigid root as a plain mesh on the jaw, the rest as a MuJoCo skin on the wall
and tip bodies. Front- and back-face vertices ride rigidly on their segment,
so the visible surface is the colliding surface; rib and interior vertices
blend between the front and back wall.

All geometry (wall lines, rib positions, wall and rib thickness, the width
taper) is measured from the mesh, so a re-exported fin needs no code change.
Lengths in this module are in mm in the jaw / assembly frame unless noted.
"""
from __future__ import annotations

import struct
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

MM = 1e-3
# Collision bits. Fins collide with the world (contype/conaffinity 1), with
# objects that only set contype 2 (e.g. the raspberry drupelets in
# make_video.py) and with the other fin, but not with their own parts, their
# own carrier or the other carrier. Carriers collide with the world only.
FIN_BITS = {"left": (4, 1 | 2 | 8), "right": (8, 1 | 2 | 4)}
CARRIER_BITS = (16, 1 | 2)
# Pins, welds and hinge limits inside the fin. MuJoCo's soft constraints give
# way in proportion to 1 / effective mass, and the fin parts weigh ~1 g, so
# these need an impedance close to 1 to hold within a fraction of a mm.
STIFF_SOLREF = (0.004, 1.0)
STIFF_SOLIMP = (0.99, 0.999, 0.001, 0.5, 2.0)


# ----------------------------------------------------------------------------- mesh
def cross2(a, b) -> float:
    """z of the cross product of two 2D vectors (np.cross needs 3D in NumPy 2)."""
    return float(a[0] * b[1] - a[1] * b[0])


def load_stl(path: Path) -> np.ndarray:
    """Triangles (n, 3, 3) of a binary STL, in file units."""
    b = Path(path).read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    rec = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    return np.frombuffer(b[84:84 + 50 * n], dtype=rec)["v"].reshape(-1, 3, 3).astype(float)


def _slice_z(tri: np.ndarray, z: float) -> list[np.ndarray]:
    """Closed 2D contours of the mesh cut by the plane z = const."""
    d = tri[:, :, 2] - z
    segs = []
    for t, dd in zip(tri, d):
        pts = []
        for i in range(3):
            a, b, da, db = t[i], t[(i + 1) % 3], dd[i], dd[(i + 1) % 3]
            if (da < 0) != (db < 0):
                pts.append((a + da / (da - db) * (b - a))[:2])
        if len(pts) == 2:
            segs.append(pts)
    key = lambda p: (round(p[0] * 1e4), round(p[1] * 1e4))  # noqa: E731
    ends = defaultdict(list)
    for i, (a, b) in enumerate(segs):
        ends[key(a)].append((i, 1))
        ends[key(b)].append((i, 0))
    used, out = set(), []
    for i in range(len(segs)):
        if i in used:
            continue
        used.add(i)
        poly = [segs[i][0], segs[i][1]]
        while True:
            nxt = next(((j, e) for j, e in ends[key(poly[-1])] if j not in used), None)
            if nxt is None:
                break
            used.add(nxt[0])
            poly.append(segs[nxt[0]][nxt[1]])
        if len(c := _simplify(np.array(poly))) >= 3:
            out.append(c)
    return out


def _simplify(p: np.ndarray, tol: float = 0.01) -> np.ndarray:
    """Drop points of a closed polyline that lie within tol of the line
    between their kept neighbours (first point not repeated)."""
    if np.allclose(p[0], p[-1]):
        p = p[:-1]
    p = np.roll(p, -int(np.argmin(p[:, 0])), axis=0)   # start at a corner
    keep, run = [p[0]], []
    for c in [*p[1:], p[0]]:
        a = keep[-1]
        ac = c - a
        n = np.linalg.norm(ac)
        if run and n > 1e-9 and max(abs(cross2(ac, q - a)) / n for q in run) > tol:
            keep.append(run[-1])
            run = []
        run.append(c)
    return np.array(keep)


def _area(p: np.ndarray) -> float:
    q = np.roll(p, -1, axis=0)
    return 0.5 * float(np.sum(p[:, 0] * q[:, 1] - q[:, 0] * p[:, 1]))


def _nearest_on(poly: np.ndarray, pt) -> np.ndarray:
    """Nearest point on an open polyline."""
    best, bd = None, np.inf
    for a, b in zip(poly[:-1], poly[1:]):
        ab = b - a
        s = np.clip(np.dot(pt - a, ab) / np.dot(ab, ab), 0, 1)
        q = a + s * ab
        if (dq := np.linalg.norm(pt - q)) < bd:
            best, bd = q, dq
    return best


def _clip_x(poly: np.ndarray, x0: float, x1: float) -> np.ndarray:
    """Part of an open polyline (monotonic in x) between x0 and x1."""
    def at(x):
        for a, b in zip(poly[:-1], poly[1:]):
            if min(a[0], b[0]) <= x <= max(a[0], b[0]) and a[0] != b[0]:
                return a + (x - a[0]) / (b[0] - a[0]) * (b - a)
        return poly[0] if x <= poly[0][0] else poly[-1]
    inner = [p for p in poly if x0 < p[0] < x1]
    return np.array([at(x0), *inner, at(x1)])


# ----------------------------------------------------------------------------- layout
@dataclass
class Rib:
    foot_in: np.ndarray     # where the rib meets the front wall's inner face
    head_in: np.ndarray     # where the rib meets the back wall's inner face
    F: np.ndarray           # rib foot on the front-wall centreline
    H: np.ndarray           # rib head on the back-wall centreline
    t_front: float          # front wall thickness here
    t_back: float           # back wall thickness here
    t_rib: float            # rib thickness


@dataclass
class Layout:
    zc: float                       # plane of the linkage (fin mid-width)
    front: np.ndarray               # front face polyline, root -> tip
    back: np.ndarray                # back face polyline, root -> tip
    outer: np.ndarray               # outer contour at zc
    ribs: list[Rib]                 # all ribs, root -> tip
    i_root: int                     # rib at the holder exit (rigid)
    modeled: list[int]              # ribs modelled as links
    i_last: int                     # last rib: back wall pins to the tip here
    i_step: int                     # index of the step in front
    x_step: float                   # front-face step where the tip pad starts
    S: np.ndarray                   # tip-block hinge on the front centreline
    tip: np.ndarray                 # fin tip
    zfit: tuple                     # z_lo = a0 + a1 x, z_hi = b0 + b1 x
    front_joints: list = field(default_factory=list)   # [(name, point, u)]
    back_joints: list = field(default_factory=list)

    def width(self, x) -> float:
        a0, a1, b0, b1 = self.zfit
        return (b0 + b1 * x) - (a0 + a1 * x)

    def z_range(self, x):
        a0, a1, b0, b1 = self.zfit
        return a0 + a1 * x, b0 + b1 * x


def layout(stl: Path, zc: float, holder_x: float, rib_stride: int) -> Layout:
    tri = load_stl(stl)
    # Width taper: z extent of x-slices, fitted linearly.
    xs, zl, zh = [], [], []
    v = tri.reshape(-1, 3)
    for x in np.linspace(v[:, 0].min() + 6, v[:, 0].max() - 1, 12):
        rot = tri[:, :, [1, 2, 0]]          # slice at x = const
        pts = np.concatenate([c for c in _slice_z(rot, x)])
        xs.append(x)
        zl.append(pts[:, 1].min())
        zh.append(pts[:, 1].max())
    a1, a0 = np.polyfit(xs, zl, 1)
    b1, b0 = np.polyfit(xs, zh, 1)

    cs = sorted(_slice_z(tri, zc), key=lambda c: -abs(_area(c)))
    outer = cs[0]
    if _area(outer) < 0:
        outer = outer[::-1]
    # Front (lower) and back (upper) face: split the CCW contour at the
    # leftmost and the rightmost point.
    i0, i1 = int(np.argmin(outer[:, 0])), int(np.argmax(outer[:, 0]))
    ring = np.roll(outer, -i0, axis=0)
    k = (i1 - i0) % len(outer)
    front = ring[:k + 1]                       # CCW: leftmost -> bottom -> tip
    back = np.vstack([ring[k:], ring[:1]])[::-1]  # leftmost -> top -> tip
    tip = outer[i1]
    # Holes between the ribs: small negative-area contours, sorted along x.
    # (the round pin holes in the root have many vertices; skip them)
    holes = [h for h in cs[1:] if len(h) <= 8 and abs(_area(h)) > 5]
    holes.sort(key=lambda h: h[:, 0].min())
    corners = []
    for h in holes:
        df = np.array([np.linalg.norm(p - _nearest_on(front, p)) for p in h])
        db = np.array([np.linalg.norm(p - _nearest_on(back, p)) for p in h])
        bot = h[np.argsort(df)[:2]]
        top = h[np.argsort(db)[:2]]
        if len(h) == 3:                        # triangular hole at the tip
            top = h[[np.argmin(db)] * 2]
        bot, top = bot[np.argsort(bot[:, 0])], top[np.argsort(top[:, 0])]
        corners.append((bot[0], bot[1], top[0], top[1]))   # BL, BR, TL, TR

    def line_dist(p, a, b):
        d = b - a
        return abs(cross2(d, p - a)) / np.linalg.norm(d)

    ribs = []
    for (BL0, BR0, TL0, TR0), (BL1, BR1, TL1, TR1) in zip(corners, corners[1:]):
        foot_in, head_in = (BR0 + BL1) / 2, (TR0 + TL1) / 2
        nf, nb = _nearest_on(front, foot_in), _nearest_on(back, head_in)
        t_rib = (line_dist(BR0, BL1, TL1) + line_dist(TR0, BL1, TL1)) / 2
        ribs.append(Rib(foot_in, head_in, (foot_in + nf) / 2, (head_in + nb) / 2,
                        float(np.linalg.norm(foot_in - nf)),
                        float(np.linalg.norm(head_in - nb)), float(t_rib)))
    # Front-face step: where the face drops toward the object (tip pad).
    fx = front[:, 0]
    jumps = [i for i in range(len(front) - 1)
             if abs(front[i + 1, 0] - front[i, 0]) < 0.5
             and front[i, 1] - front[i + 1, 1] > 1.0 and fx[i] > holder_x]
    i_step = jumps[0]
    x_step = float(front[i_step, 0])
    i_root = min(range(len(ribs)), key=lambda i: abs(ribs[i].foot_in[0] - holder_x))
    i_last = max(i for i, r in enumerate(ribs) if r.foot_in[0] > x_step)
    inner = [i for i in range(i_root + 1, i_last) if ribs[i].foot_in[0] < x_step]
    modeled = inner[rib_stride - 1::rib_stride]
    if inner[-1] not in modeled:   # always model the rib closest to the pad
        modeled.append(inner[-1])
    t_f = np.median([r.t_front for r in ribs[i_root:i_last]])
    S = front[i_step] + np.array([0.0, t_f / 2])
    lay = Layout(zc, front, back, outer, ribs, i_root, modeled, i_last, i_step, x_step, S,
                 tip, (a0, a1, b0, b1))
    # Joints, with their position u along the rib sequence (rib i at u = i).
    lay.front_joints = [("front0", ribs[i_root].F, float(i_root))]
    lay.front_joints += [(f"front{n + 1}", ribs[i].F, float(i))
                         for n, i in enumerate(modeled)]
    lay.front_joints.append(("tip", S, None))      # u filled in by _u_of()
    lay.back_joints = [("back0", ribs[i_root].H, float(i_root))]
    lay.back_joints += [(f"back{n + 1}", ribs[i].H, float(i))
                        for n, i in enumerate(modeled)]
    u_step = _u_of(lay, S)[0]
    lay.front_joints[-1] = ("tip", S, u_step)
    return lay


def _u_of(lay: Layout, p) -> tuple[float, float]:
    """(u, t) of a point: between rib lines floor(u) and floor(u) + 1, at the
    fraction t from the front-wall centreline (0) to the back one (1)."""
    ribs = lay.ribs
    F = [r.F for r in ribs] + [lay.tip]
    H = [r.H for r in ribs] + [lay.tip]
    p = np.asarray(p, float)

    def side(i):   # > 0 if p is tip-side of rib line i
        d = H[i] - F[i]
        return cross2(d, p - F[i]) * -1

    if side(0) < 0:
        return -1.0, 0.0
    for i in range(len(ribs)):
        if i == len(ribs) - 1 or side(i + 1) < 0:
            # Invert the bilinear map of the quad F_i F_i+1 H_i+1 H_i.
            lo, hi = 0.0, 1.0
            for _ in range(40):
                s = (lo + hi) / 2
                a = F[i] + s * (F[i + 1] - F[i])
                b = H[i] + s * (H[i + 1] - H[i])
                if cross2(b - a, p - a) * -1 > 0:
                    lo = s
                else:
                    hi = s
            s = (lo + hi) / 2
            a = F[i] + s * (F[i + 1] - F[i])
            b = H[i] + s * (H[i + 1] - H[i])
            ab = b - a
            t = np.dot(p - a, ab) / np.dot(ab, ab) if np.dot(ab, ab) > 1e-9 else 0.0
            return i + s, float(t)
    return float(len(ribs)), 0.0


# ----------------------------------------------------------------------------- model
def _joint_index(joints, u) -> int:
    """Index of the chain segment that contains position u."""
    k = 0
    for n, (_, _, uj) in enumerate(joints):
        if u >= uj - 1e-9:
            k = n
    return k


def hull_points(lay: Layout, poly2d) -> np.ndarray:
    """Prism of a 2D region with the fin's width taper (mm, jaw frame)."""
    pts = []
    for x, y in poly2d:
        zlo, zhi = lay.z_range(x)
        pts += [(x, y, zlo), (x, y, zhi)]
    return np.array(pts)


def regions(lay: Layout) -> dict[str, np.ndarray]:
    """2D collision regions per body (mm, jaw frame)."""
    out = {}
    ribs = lay.ribs
    fj, bj = lay.front_joints, lay.back_joints

    def offset(poly, t, sign):
        """Shift a face polyline into the fin by thickness t."""
        res = []
        for i, p in enumerate(poly):
            a, b = poly[max(i - 1, 0)], poly[min(i + 1, len(poly) - 1)]
            d = (b - a) / np.linalg.norm(b - a)
            res.append(p + sign * t * np.array([-d[1], d[0]]))
        return np.array(res)

    fr = lay.front[:lay.i_step + 1]              # root .. top of the step
    for n in range(len(fj) - 1):
        x0, x1 = fj[n][1][0], fj[n + 1][1][0]
        face = _clip_x(fr, x0, x1)
        t = np.median([r.t_front for r in ribs[lay.i_root:lay.i_last]])
        out[fj[n][0]] = np.vstack([face, offset(face, t, +1)])
    # Tip block: front face from the step to the tip, back face from the last
    # rib head to the tip.
    hl = ribs[lay.i_last]
    nb = _nearest_on(lay.back, hl.head_in)
    tipface = lay.front[lay.i_step:]             # step .. tip
    tipback = lay.back[lay.back[:, 0] > nb[0]]
    out["tip"] = np.vstack([tipface, tipback, nb, hl.head_in,
                            lay.ribs[lay.i_last].foot_in])
    for n in range(len(bj)):
        x0 = bj[n][1][0]
        x1 = bj[n + 1][1][0] if n + 1 < len(bj) else hl.H[0]
        face = _clip_x(lay.back, x0, x1)
        t = np.median([r.t_back for r in ribs[lay.i_root:lay.i_last]])
        out[bj[n][0]] = np.vstack([face, offset(face, t, -1)])
    # Root block outside / around the holder (rigid with the jaw).
    r0 = ribs[lay.i_root]
    nf, nb0 = _nearest_on(lay.front, r0.foot_in), _nearest_on(lay.back, r0.head_in)
    root = [p for p in lay.outer if cross2(r0.H - r0.F, p - r0.F) > 0]
    out["root"] = np.vstack([root, nf, nb0])
    return out


def write_stl(path: Path, tri: np.ndarray) -> None:
    """Binary STL (writes only if the content changed)."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(tri), dtype=[("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    rec["n"], rec["v"] = n, tri.reshape(-1, 9)
    data = (b"fin root, generated by simulation/tools/fin_ray.py".ljust(80, b" ")
            + struct.pack("<I", len(tri)) + rec.tobytes())
    path = Path(path)
    if not path.exists() or path.read_bytes() != data:
        path.write_bytes(data)


ROOT_MESH = "soft_fin_root"   # assets/paraflex/soft_fin_root.stl (generated)


def add_fin_assets(spec: mujoco.MjSpec, lay: Layout, root_tri: np.ndarray) -> None:
    """Collision hull meshes, one per fin body, in that body's frame (m), and
    the visual mesh of the rigid root (written next to the other meshes).

    The root mesh is the part of soft_fin.stl that the skin leaves out, so it
    is open where the skin continues it. Do not close or recut it by hand: a
    shorter root leaves a see-through band at the holder exit."""
    write_stl(Path(spec.modelfiledir) / spec.meshdir / f"paraflex/{ROOT_MESH}.stl", root_tri)
    mesh = spec.add_mesh()
    mesh.name = f"paraflex_{ROOT_MESH}"
    mesh.file = f"paraflex/{ROOT_MESH}.stl"
    mesh.scale = (MM, MM, MM)
    origin = {name: pt for name, pt, _ in lay.front_joints + lay.back_joints}
    origin["root"] = np.zeros(2)
    for name, poly in regions(lay).items():
        o = np.array([*origin[name], lay.zc])
        if name == "root":
            o = np.zeros(3)
        mesh = spec.add_mesh()
        mesh.name = f"paraflex_fin_{name}"
        mesh.uservert = ((hull_points(lay, poly) - o) * MM).flatten()


def _weld(tri: np.ndarray, max_angle_deg: float = 35.0):
    """Shared vertices for smooth faces, split along sharp edges."""
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    cos_max = np.cos(np.radians(max_angle_deg))
    groups = defaultdict(list)              # position -> [(vertex id, normal)]
    verts, faces = [], []
    for f, t in enumerate(tri):
        face = []
        for p in t:
            key = tuple(np.round(p, 4))
            vid = next((vi for vi, vn in groups[key] if np.dot(vn, n[f]) > cos_max), None)
            if vid is None:
                vid = len(verts)
                verts.append(p)
                groups[key].append((vid, n[f]))
            face.append(vid)
        faces.append(face)
    return np.array(verts), np.array(faces, int)


def skin_binding(lay: Layout, stl: Path):
    """Skin vertices (mm), faces and per-vertex bone weights, plus the
    triangles that only touch the rigid root (rendered as a plain mesh)."""
    tri = load_stl(stl)
    verts, faces = _weld(tri)
    fj, bj = lay.front_joints, lay.back_joints
    u_tip_front = fj[-1][2]
    u_last = float(lay.i_last)
    # Rib thickness in u units, to keep each modelled rib's two faces on the
    # same bones (the joint is at the rib's centre line).
    snap = {}
    for i in lay.modeled:
        snap[i] = 0.5 * lay.ribs[i].t_rib + 0.15
    weights = []
    cache = {}
    for v in verts:
        key = (round(v[0], 3), round(v[1], 3))
        if key not in cache:
            cache[key] = _bind_point(lay, v[:2], fj, bj, u_tip_front, u_last, snap)
        weights.append(cache[key])
    rigid = np.array([w == {"root": 1.0} for w in weights])
    root_only = rigid[faces].all(axis=1)
    faces = faces[~root_only]
    keep = np.unique(faces)
    remap = -np.ones(len(verts), int)
    remap[keep] = np.arange(len(keep))
    return verts[keep], remap[faces], [weights[i] for i in keep], tri[root_only]


def _bind_point(lay, p, fj, bj, u_tip_front, u_last, snap):
    if p[0] < lay.ribs[lay.i_root].F[0] - 3:      # deep in the holder
        return {"root": 1.0}
    u, t = _u_of(lay, p)
    if u <= lay.i_root:
        return {"root": 1.0}
    if u >= u_last:
        return {"tip": 1.0}
    for i, w in snap.items():                     # on a modelled rib
        r = lay.ribs[i]
        d = r.H - r.F
        if abs(cross2(d, p - r.F)) / np.linalg.norm(d) < w:
            u = float(i)
    t = float(np.clip(t, 0.0, 1.0))
    if u >= u_tip_front:
        front = "tip"
    else:
        front = fj[_joint_index(fj[:-1], u)][0]
    back = bj[_joint_index(bj, u)][0]
    out = defaultdict(float)
    out[front] += 1 - t
    out[back] += t
    return {k: w for k, w in out.items() if w > 1e-6}


@dataclass
class FinParams:
    E: float            # Pa, effective Young's modulus of the printed TPU
    mass: float         # kg, whole fin
    damping_time: float  # s, stiffness-proportional joint damping
    dt_ref: float       # s, smallest timestep the hinges must be stable at
    friction: tuple
    solref: tuple
    solimp: tuple
    wall_range: float = 0.6   # rad, bend limit per wall hinge
    rib_range: float = 1.0    # rad, bend limit per rib half


def add_fin(spec: mujoco.MjSpec, jaw: mujoco.MjsBody, side: str, prefix: str,
            lay: Layout, fp: FinParams, material: str, skin_data) -> dict:
    """Add one fin to the jaw body. Returns {part name: body}."""
    ct, ca = FIN_BITS[side]
    fj, bj = lay.front_joints, lay.back_joints
    zc = lay.zc
    name = lambda part: f"{prefix}paraflex_{side}_fin_{part}"  # noqa: E731
    t_f = float(np.median([r.t_front for r in lay.ribs[lay.i_root:lay.i_last]]))
    t_b = float(np.median([r.t_back for r in lay.ribs[lay.i_root:lay.i_last]]))
    reg = regions(lay)
    # Mass: share of the hull areas, normalised to the fin mass.
    areas = {k: abs(_area(_hull2d(v))) * lay.width(np.mean(v[:, 0])) for k, v in reg.items()}
    rib_vol = {i: lay.ribs[i].t_rib * np.linalg.norm(lay.ribs[i].H - lay.ribs[i].F)
               * lay.width(lay.ribs[i].F[0]) for i in lay.modeled}
    total = sum(areas.values()) + sum(rib_vol.values())
    mass = {k: fp.mass * a / total for k, a in areas.items()}
    rib_mass = {i: fp.mass * a / total for i, a in rib_vol.items()}

    def collision(body, part):
        g = body.add_geom()
        g.name = name(part)
        g.type = mujoco.mjtGeom.mjGEOM_MESH
        g.meshname = f"paraflex_fin_{part}"
        g.mass = mass[part]
        g.contype, g.conaffinity = ct, ca
        g.group = 3
        g.material = material
        g.friction = fp.friction
        # MuJoCo's soft contacts give way in proportion to 1 / effective mass;
        # the fin parts weigh ~1 g, so their contacts need a high impedance
        # (solimp near 1) to stay within ~0.5 mm. The priority makes the
        # fin's solref/solimp (and friction and condim) win over the other
        # geom's in the contact; MuJoCo 4.1 removed the per-geom solmix.
        g.solref, g.solimp = fp.solref, fp.solimp
        g.priority = 1
        g.condim = 4
        return g

    def hinge(body, jname, k, rng=None):
        j = body.add_joint()
        j.name = jname
        j.type = mujoco.mjtJoint.mjJNT_HINGE
        j.axis = (0, 0, 1)
        j.stiffness[0] = k
        j.damping[0] = k * fp.damping_time
        # Hinge springs are integrated explicitly: armature keeps their period
        # well above the timestep.
        j.armature = max(k * (fp.dt_ref / 0.3) ** 2, 1e-9)
        rng = fp.wall_range if rng is None else rng
        r = np.degrees(rng) if spec.compiler.degree else rng
        j.range = (-r, r)
        j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j.solref_limit, j.solimp_limit = STIFF_SOLREF, STIFF_SOLIMP
        return j

    def beam_k(points, n, t, rigid_after=False):
        """Rotational spring at joint n of a chain: E I / mean adjacent length."""
        la = np.linalg.norm(points[n] - points[n - 1]) if n > 0 else 0.0
        lb = 0.0 if (rigid_after or n + 1 >= len(points)) else np.linalg.norm(
            points[n + 1] - points[n])
        L = (la + lb) / 2 * MM
        width = lay.width(points[n][0]) * MM
        return fp.E * width * (t * MM) ** 3 / 12 / L

    bodies = {}
    collision(jaw, "root")
    def wall_stretch(body, jname, direction, t, length):
        """Axial spring of a whole wall (E A / L), lumped at its root."""
        j = body.add_joint()
        j.name = jname
        j.type = mujoco.mjtJoint.mjJNT_SLIDE
        j.axis = (*direction, 0.0)
        k = fp.E * lay.width(lay.ribs[lay.i_root].F[0]) * MM * t * MM / (length * MM)
        j.stiffness[0] = k
        j.damping[0] = k * fp.damping_time
        j.armature = k * (fp.dt_ref / 0.3) ** 2
        j.range = (-0.004, 0.004)
        j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
        j.solref_limit, j.solimp_limit = STIFF_SOLREF, STIFF_SOLIMP

    def unit(v):
        return v / np.linalg.norm(v)

    # Front wall chain and tip block.
    pts = [p for _, p, _ in fj]
    parent, prev = jaw, np.zeros(2)
    for n, (part, p, _) in enumerate(fj):
        b = parent.add_body()
        b.name = name(part)
        b.pos = (*((p - prev) * MM), zc * MM if parent is jaw else 0.0)
        if n == 0:
            wall_stretch(b, name("front_stretch"), unit(pts[1] - pts[0]), t_f,
                         sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))
        k = beam_k(pts, n, t_f, rigid_after=(n == len(fj) - 1))
        hinge(b, name(part), k)
        collision(b, part)
        bodies[part] = b
        parent, prev = b, p
    # Back wall chain; its last segment runs into the solid tip block.
    hl = lay.ribs[lay.i_last]
    bpts = [p for _, p, _ in bj] + [hl.H]
    parent, prev = jaw, np.zeros(2)
    for n, (part, p, _) in enumerate(bj):
        b = parent.add_body()
        b.name = name(part)
        b.pos = (*((p - prev) * MM), zc * MM if parent is jaw else 0.0)
        if n == 0:
            wall_stretch(b, name("back_stretch"), unit(bpts[1] - bpts[0]), t_b,
                         sum(np.linalg.norm(np.diff(bpts, axis=0), axis=1)))
        hinge(b, name(part), beam_k(bpts, n, t_b))
        collision(b, part)
        bodies[part] = b
        parent, prev = b, p
    eq = spec.add_equality()
    eq.name = name("tip_weld")
    eq.type = mujoco.mjtEq.mjEQ_WELD
    eq.objtype = mujoco.mjtObj.mjOBJ_BODY
    eq.name1, eq.name2 = name(bj[-1][0]), name("tip")
    eq.data[:3] = np.r_[(hl.H - bj[-1][1]) * MM, 0.0]
    eq.data[3:10] = 0.0          # relative pose: taken from the rest pose
    eq.data[10] = 1.0
    eq.solref, eq.solimp = STIFF_SOLREF, STIFF_SOLIMP
    # Ribs: clamped to both walls, they bend in an S under shear, with the
    # inflection point at mid-length. Each rib is two rigid halves, one hinged
    # on the front segment that starts at its foot, one on the back segment
    # that starts at its head, each with a 6 E I / L spring, pinned together
    # at mid-length. A modelled rib stands for the real ribs up to the next
    # modelled one (their stiffness adds up).
    stride = np.diff([lay.i_root, *lay.modeled, lay.i_last]).tolist()
    for n, i in enumerate(lay.modeled):
        r = lay.ribs[i]
        L = np.linalg.norm(r.H - r.F)
        Ir = lay.width(r.F[0]) * MM * (r.t_rib * MM) ** 3 / 12
        k = 6 * fp.E * Ir / (L * MM) * stride[n]
        mid = (r.H - r.F) / 2
        halves = []
        for half, parent_b, vec in (("a", bodies[f"front{n + 1}"], mid),
                                    ("b", bodies[f"back{n + 1}"], -mid)):
            rb = parent_b.add_body()
            rb.name = name(f"rib{n + 1}{half}")
            hinge(rb, rb.name, k, rng=fp.rib_range)
            g = rb.add_geom()
            g.type = mujoco.mjtGeom.mjGEOM_CAPSULE
            g.fromto = (0, 0, 0, *(vec * MM), 0)
            g.size[0] = r.t_rib / 2 * MM
            g.mass = rib_mass[i] / 2
            g.contype = g.conaffinity = 0
            g.group = 5
            halves.append(rb)
        eq = spec.add_equality()
        eq.name = name(f"rib{n + 1}_pin")
        eq.type = mujoco.mjtEq.mjEQ_CONNECT
        eq.objtype = mujoco.mjtObj.mjOBJ_BODY
        eq.name1, eq.name2 = halves[0].name, halves[1].name
        eq.data[:3] = np.r_[mid * MM, 0.0]
        eq.solref, eq.solimp = STIFF_SOLREF, STIFF_SOLIMP
    # Visible fin: the rigid root as a mesh on the jaw, the rest as a skin on
    # the front, tip and back bodies (and the jaw, along the root seam).
    g = jaw.add_geom()
    g.type = mujoco.mjtGeom.mjGEOM_MESH
    g.meshname = f"paraflex_{ROOT_MESH}"
    g.material = material
    g.contype = g.conaffinity = 0
    g.group, g.density = 2, 0
    verts, faces, weights = skin_data
    bone_names = ["root", *[n for n, _, _ in fj], *[n for n, _, _ in bj]]
    origin = {"root": np.zeros(3)}
    origin.update({n: np.array([*p, zc]) for n, p, _ in fj + bj})
    vid = {b: [] for b in bone_names}
    vw = {b: [] for b in bone_names}
    for i, w in enumerate(weights):
        for b, x in w.items():
            vid[b].append(i)
            vw[b].append(round(x, 4))
    used = [b for b in bone_names if vid[b]]
    sk = spec.add_skin()
    sk.name = name("skin")
    sk.material = material
    sk.group = 2
    sk.vert = np.round(verts * MM, 6).flatten()
    sk.face = faces.flatten()
    sk.bodyname = [jaw.name if b == "root" else name(b) for b in used]
    sk.bindpos = np.concatenate([origin[b] * MM for b in used])
    sk.bindquat = np.tile([1.0, 0, 0, 0], len(used))
    sk.vertid = [vid[b] for b in used]
    sk.vertweight = [vw[b] for b in used]
    return bodies


def _hull2d(pts: np.ndarray) -> np.ndarray:
    pts = sorted(map(tuple, np.asarray(pts)[:, :2]))
    if len(pts) < 3:
        return np.array(pts)

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and cross2(np.subtract(h[-1], h[-2]),
                                         np.subtract(p, h[-2])) <= 0:
                h.pop()
            h.append(p)
        return h
    lo, hi = half(pts), half(pts[::-1])
    return np.array(lo[:-1] + hi[:-1])
