# Fast ray tests for the pipeline: a numpy box test over every object first, then Object.ray_cast only on the objects a
# ray can reach, nearest first. scene.ray_cast walks every object of a robot for every ray (62 % of the planning time on
# a 16M-tri robot). Same answers as the scene.ray_cast versions in build.py / pipeline.py, except where those gave up
# after 8-10 hits, or stepped 2 um past the part's own face and so past another part's face in that same plane.
#   enable(build, scene, depsgraph)  swaps build.ray_hits and build.point_visible (pipeline.py does this)
#   reset()                          after objects are added, moved or given other meshes
# SIMPLIFY_CLASSIC=1 keeps the old ray code (to compare the two).
import os
import numpy as np
from mathutils import Vector

CLASSIC = os.environ.get("SIMPLIFY_CLASSIC", "") == "1"
_state = {}


class Fast:
    def __init__(s, sc, dg):
        s.dg = dg
        s.obs = [o for o in sc.objects if o.type == 'MESH' and len(o.data.polygons) and o.visible_get()]
        lo, hi = [], []
        for o in s.obs:
            M = np.array(o.matrix_world)
            c = np.array(o.bound_box) @ M[:3, :3].T + M[:3, 3]
            lo.append(c.min(0)); hi.append(c.max(0))
        s.lo = np.array(lo).reshape(-1, 3) - 1e-5
        s.hi = np.array(hi).reshape(-1, 3) + 1e-5
        s.names = np.array([o.name for o in s.obs])
        s.all = np.ones(len(s.obs), bool)
        s._m, s._masks = {}, {}

    def near(s, o, d, L, mask):
        """Numbers of the objects whose box the segment o..o+d*L touches, nearest first, and every box's entry distance."""
        o, d = np.asarray(o, float), np.asarray(d, float)
        iv = 1.0 / np.where(np.abs(d) < 1e-12, 1e-12, d)
        a, b = (s.lo - o) * iv, (s.hi - o) * iv
        t0, t1 = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
        k = np.flatnonzero((t1 >= np.maximum(t0, 0)) & (t0 <= L) & mask)
        return k[np.argsort(t0[k])], t0

    def cast(s, k, o, d, L):
        """First hit on object k within L (world units): (distance, local normal, matrices) or None."""
        m = s._m.get(k)
        if m is None:
            M = s.obs[k].matrix_world
            Mi = M.inverted()
            m = s._m[k] = (M.copy(), Mi, M.to_3x3().inverted().transposed(), Mi.to_3x3())
        dl = m[3] @ d
        f = dl.length
        try:
            ok, loc, nrm, _ = s.obs[k].ray_cast(m[1] @ o, dl / f, distance=L * f, depsgraph=s.dg)
        except RuntimeError:  # "no evaluated mesh data": the object got another mesh since the last update
            s.dg.update()
            ok, loc, nrm, _ = s.obs[k].ray_cast(m[1] @ o, dl / f, distance=L * f, depsgraph=s.dg)
        return ((m[0] @ loc - o).length, nrm, m) if ok else None

    def mask(s, names):
        fs = names if isinstance(names, frozenset) else frozenset(names)
        r = s._masks.get(fs)
        if r is None:
            r = s._masks[fs] = np.isin(s.names, list(fs)) if fs else np.zeros(len(s.names), bool)
        return r

    def nearest(s, o, d, L, skip):
        """(distance, name) of the first hit within L on any object whose name is not in skip, or None."""
        best = None
        ks, t0 = s.near(o, d, L, s.all)
        for k in ks:
            if best and t0[k] > best[0]:
                break
            if s.names[k] in skip:
                continue
            h = s.cast(k, o, d, L)
            if h and (best is None or h[0] < best[0]):
                best = (h[0], s.obs[k].name)
        return best

    def escapes(s, o, d, mask, floor_z, max_dist=4.0):
        """True if nothing in mask, and not the floor plane, blocks the ray (build.ray_escapes)."""
        limit, floor = max_dist, False
        if d.z < -1e-6:
            tf = (o.z - floor_z) / -d.z
            if tf < limit:
                limit, floor = max(tf, 0.0), True
        if floor and limit <= 0:
            return False
        for k in s.near(o, d, limit, mask)[0]:
            if s.cast(k, o, d, limit):
                return False
        return not floor


def fast(sc, dg):
    if "f" not in _state:
        _state["f"] = Fast(sc, dg)
    return _state["f"]


def reset():
    _state.clear()


def enable(build, sc, dg):
    if CLASSIC:
        return False
    reset()

    def point_visible(scene, depsgraph, origin_w, normal_w, occluders, floor_z, dense=False):
        f = fast(scene, depsgraph)
        n = np.asarray(normal_w, float)
        n = n / np.linalg.norm(n)
        u, w = build.geo.perp_basis(n)
        mk, o = f.mask(occluders), Vector(origin_w)
        for hx, hy, hz in (build.HEMI_DENSE if dense else build.HEMI):
            if f.escapes(o, Vector(u * hx + w * hy + n * hz).normalized(), mk, floor_z):
                return True
        return False

    def ray_hits(scene, depsgraph, obj, p_local, d_local, dist):
        M = obj.matrix_world
        o, dv = M @ Vector(p_local), M.to_3x3() @ Vector(d_local * dist)
        L = dv.length
        if L <= 0:
            return False
        h = fast(scene, depsgraph).nearest(o, dv / L, L, build.SEE_THROUGH)
        return bool(h) and h[1] != obj.name

    build.point_visible, build.ray_hits = point_visible, ray_hits
    return True


def flush_hit(sc, dg, o, ow, dw):
    """A different object has a face in the plane 0.5 mm along dw (pipeline._flush_hit)."""
    h = fast(sc, dg).nearest(ow, dw, 7.5e-4, {o.name})
    return bool(h) and abs(h[0] - 5e-4) < 2.5e-4


def flush_same(sc, dg, o, ow, dw, nw):
    """A different object's face 0.5 mm along dw that faces like nw (pipeline._flush_same)."""
    f = fast(sc, dg)
    for k in f.near(ow, dw, 7.5e-4, f.all)[0]:
        if f.obs[k].name == o.name:
            continue
        p, left = ow, 7.5e-4
        for _ in range(4):
            h = f.cast(k, p, dw, left)
            if not h:
                break
            loc = p + dw * h[0]
            if abs((loc - ow).length - 5e-4) < 2.5e-4 and (h[2][2] @ h[1]).normalized().dot(nw) > 0.9:
                return True
            p = loc + dw * 2e-6
            left = 7.5e-4 - (p - ow).length
            if left <= 0:
                break
    return False
