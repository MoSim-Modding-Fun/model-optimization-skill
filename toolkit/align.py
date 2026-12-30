# Rigid alignment of a library asset onto a CAD part (PCA starts + ICP), numpy only.
import bpy, math, itertools
import numpy as np
from mathutils import Matrix
from mathutils.bvhtree import BVHTree
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geo  # noqa: E402
import paths  # noqa: E402

LIB = paths.components(required=False)  # None until the asset library is configured (install.sh)


def append_object(blend, name):
    with bpy.data.libraries.load(blend, link=False) as (src, dst):
        if name not in src.objects:
            raise KeyError(f"{name} not in {blend}")
        dst.objects = [name]
    return dst.objects[0]


def world_mesh_arrays(obj, me=None):
    me = me or obj.data
    co, tri, mat = geo.mesh_arrays(me)
    M = np.array(obj.matrix_world)
    co = co @ M[:3, :3].T + M[:3, 3]
    return co, tri


def _nn(src, dst, chunk=2000):
    out_d = np.empty(len(src))
    out_i = np.empty(len(src), np.int64)
    dn = (dst ** 2).sum(1)
    for s in range(0, len(src), chunk):
        a = src[s:s + chunk]
        d2 = (a ** 2).sum(1)[:, None] + dn[None, :] - 2 * a @ dst.T
        i = np.argmin(d2, axis=1)
        out_i[s:s + chunk] = i
        out_d[s:s + chunk] = np.sqrt(np.maximum(d2[np.arange(len(a)), i], 0))
    return out_d, out_i


def _kabsch(P, Q):
    cp, cq = P.mean(0), Q.mean(0)
    H = (P - cp).T @ (Q - cq)
    U, S, Vt = np.linalg.svd(H)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    return R, cq - R @ cp


def _rotations24():
    out = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            P = np.zeros((3, 3))
            for i in range(3):
                P[i, perm[i]] = signs[i]
            if np.linalg.det(P) > 0:
                out.append(P)
    return out


def icp(S, T, R, t, iters):
    for _ in range(iters):
        X = S @ R.T + t
        d, i = _nn(X, T)
        keep = d <= np.percentile(d, 90)
        dR, dt = _kabsch(X[keep], T[i[keep]])
        R, t = dR @ R, dR @ t + dt
    return R, t


def chamfer(S, T, R, t):
    X = S @ R.T + t
    a, _ = _nn(X, T)
    b, _ = _nn(T, X)
    return float(a.mean()), float(b.mean())


def align_all_pairs(src_co, src_tri, dst_co, dst_tri, rng=None, tiebreak=None):
    """Returns (R, t, (mean src->dst, mean dst->src)) mapping src points onto dst.
    tiebreak="bbox" (opt-in): among near-ties first keep the fits whose world bbox extents match the target's (a
    1-stage MAXPlanetary scored 1.70 mm turned 90 deg about its output axis vs 1.79 mm in the CAD's pose)."""
    rng = rng or np.random.default_rng(1)
    S, _ = geo.sample_surface(src_co, src_tri, 1500, rng)
    T, _ = geo.sample_surface(dst_co, dst_tri, 6000, rng)
    cS, aS = geo.pca_axes(S)
    cT, aT = geo.pca_axes(T)
    if np.linalg.det(aS) < 0:
        aS[2] *= -1
    if np.linalg.det(aT) < 0:
        aT[2] *= -1
    starts = []
    inits = [aT.T @ P @ aS for P in _rotations24()] + list(_rotations24())
    for R0 in inits:
        if np.linalg.det(R0) < 0:
            continue
        t0 = cT - R0 @ cS
        R1, t1 = icp(S, T, R0, t0, 8)
        starts.append((sum(chamfer(S, T, R1, t1)), R1, t1))
    starts.sort(key=lambda x: x[0])
    S2, _ = geo.sample_surface(src_co, src_tri, 4000, rng)
    T2, _ = geo.sample_surface(dst_co, dst_tri, 15000, rng)
    refined = []
    for _, R, t in starts[:8 if tiebreak == "bbox" else 4]:  # bbox tie-break: the right pose can rank 4th-8th
        R, t = icp(S2, T2, R, t, 30)
        refined.append((R, t, chamfer(S2, T2, R, t)))
    # flat boxes (Pigeon, roboRIO...) fit almost equally well flipped; CAD and library usually share
    # the same local axes, so among near-ties prefer the rotation closest to identity
    lo = min(sum(c) for _, _, c in refined)
    near = [r for r in refined if sum(r[2]) <= lo * 1.10]
    if tiebreak == "bbox":
        ext_t = np.ptp(dst_co, axis=0)
        diff = [float(np.abs(np.ptp(src_co @ R.T + t, axis=0) - ext_t).sum()) for R, t, _ in near]
        near = [r for r, d_ in zip(near, diff) if d_ <= min(diff) + 1e-3]
    return max(near, key=lambda r: np.trace(r[0]))


# --- the same fit with a k-d tree instead of the all-pairs distance table (38-105 s per motor -> 2-6 s; same samples,
# starts and tie rules), the answers kept on disk (SIMPLIFY_CACHE), and one fit per CAD shape: a part that is a moved
# copy of an already fitted one (same triangles, rigid residual < 0.01 mm) takes that fit through the exact move, so
# repeated motors also all sit the same way in their CAD housings.
def _tree(P):
    from mathutils.kdtree import KDTree
    k, c = KDTree(len(P)), P.mean(0)
    for i, p in enumerate(((P - c) * 1000).tolist()):  # centred, in mm: keeps the tree's float32 exact enough
        k.insert(p, i)
    k.balance()
    return k, c, P


def _tnn(X, tr):
    k, c, P = tr
    f = k.find
    i = np.fromiter((f(q)[1] for q in ((X - c) * 1000).tolist()), np.int64, len(X))
    return np.sqrt(((X - P[i]) ** 2).sum(1)), i


def _ticp(S, tT, R, t, iters):
    for _ in range(iters):
        X = S @ R.T + t
        d, i = _tnn(X, tT)
        keep = d <= np.percentile(d, 90)
        dR, dt = _kabsch(X[keep], tT[2][i[keep]])
        R, t = dR @ R, dR @ t + dt
    return R, t


def _tchamfer(S, tS, tT, R, t):
    return float(_tnn(S @ R.T + t, tT)[0].mean()), float(_tnn((tT[2] - t) @ R, tS)[0].mean())


def _on_surface(X, bvh):
    """Nearest points on a mesh surface and their distances."""
    r = [bvh.find_nearest(x) for x in X.tolist()]
    return np.array([q[0] for q in r]), np.array([q[3] for q in r])


def _fit(src_co, src_tri, dst_co, dst_tri, tiebreak=None):
    rng = np.random.default_rng(1)
    src_co = np.asarray(src_co, float)
    S, _ = geo.sample_surface(src_co, src_tri, 1500, rng)
    T, _ = geo.sample_surface(dst_co, dst_tri, 6000, rng)
    cS, aS = geo.pca_axes(S)
    cT, aT = geo.pca_axes(T)
    if np.linalg.det(aS) < 0:
        aS[2] *= -1
    if np.linalg.det(aT) < 0:
        aT[2] *= -1
    s_, tS, tT, back = S[:700], _tree(S), _tree(T), T[:1500]
    rough = lambda R, t: float(_tnn(S @ R.T + t, tT)[0].mean() + _tnn((back - t) @ R, tS)[0].mean())
    starts = []
    for R0 in [aT.T @ P @ aS for P in _rotations24()] + list(_rotations24()):
        if np.linalg.det(R0) < 0:
            continue
        R, t = _ticp(s_, tT, R0, cT - R0 @ cS, 8)
        starts.append((rough(R, t), R, t))
    starts.sort(key=lambda x: x[0])
    S2, _ = geo.sample_surface(src_co, src_tri, 4000, rng)
    T2, _ = geo.sample_surface(dst_co, dst_tri, 15000, rng)
    tS, tT, refined = _tree(S2), _tree(T2), []
    full = lambda R, t: float(_tnn(S2 @ R.T + t, tT)[0].mean() + _tnn((T2[:4000] - t) @ R, tS)[0].mean())
    for _, R, t in _apart(starts, 6):
        R, t = _ticp(S2[:2000], tT, R, t, 12)
        refined.append((full(R, t), R, t))
    refined.sort(key=lambda x: x[0])
    # A motor is nearly the same turned about its own axis: the 48 starts (90 deg steps) can all settle on a wrong turn
    # (terminals, bolt circle) or end for end, and ICP hardly turns a round body. Find that axis and look at every 6 deg
    # about it, both ways round.
    few, fewT = S2[:500], T2[:500]
    _, R1, t1 = refined[0]

    def turned(Q, c, slides=3):
        R, t = R1 @ Q, R1 @ (c - Q @ c) + t1
        for _ in range(slides):  # slide only
            X = few @ R.T + t
            d, i = _tnn(X, tT)
            keep = d <= np.percentile(d, 80)
            t = t + (tT[2][i[keep]] - X[keep]).mean(0)
        return float(_tnn(few @ R.T + t, tT)[0].mean() + _tnn((fewT - t) @ R, tS)[0].mean()), R, t

    c1 = (S2.min(0) + S2.max(0)) / 2
    main = min(aS, key=lambda a: np.mean([turned(_turn(a, q * np.pi / 6), c1, 2)[0] for q in (1, 2, 4, 5, 7, 8, 10, 11)]))
    for _, R, t in refined[1:]:  # the principal axis is a few degrees off; two good poses give the exact one between them
        Q, u = R1.T @ R, R1.T @ (t - t1)
        ax = np.array([Q[2, 1] - Q[1, 2], Q[0, 2] - Q[2, 0], Q[1, 0] - Q[0, 1]])
        n = np.linalg.norm(ax)  # 2 sin(angle)
        if n > .17 and abs(ax @ main) > .9 * n:
            main = ax / n
            c1 = c1 + np.linalg.lstsq(np.eye(3) - Q, u - (np.eye(3) - Q) @ c1, rcond=1e-3)[0]
            break
    side = np.cross(main, np.eye(3)[np.argmin(np.abs(main))])
    flip = _turn(side / np.linalg.norm(side), np.pi)
    scan = [turned(F @ _turn(main, k * np.pi / 30), c1) for F in (np.eye(3), flip) for k in range(60)]
    scan.sort(key=lambda x: x[0])
    for _, R, t in _apart(scan, 10, 2.98):  # over about 8 deg apart
        R, t = _ticp(S2[:2000], tT, R, t, 12)
        refined.append((full(R, t), R, t))
    refined.sort(key=lambda x: x[0])
    # Distances to sampled points carry a floor of about half the sample spacing, enough to call a motor turned 8 deg a
    # tie: finish the candidates on the exact CAD surface and compare them there.
    bD = BVHTree.FromPolygons(np.asarray(dst_co).tolist(), np.asarray(dst_tri).tolist())
    bS = BVHTree.FromPolygons(src_co.tolist(), np.asarray(src_tri).tolist())
    done = []
    for c, R, t in _apart([r for r in refined if r[0] <= refined[0][0] * 1.15], 10):
        for n in (1200,) * 12 + (4000,) * 6:
            X = S2[:n] @ R.T + t
            Y, d = _on_surface(X, bD)
            keep = d <= np.percentile(d, 90)
            dR, dt = _kabsch(X[keep], Y[keep])
            R, t = dR @ R, dR @ t + dt
        a, b = _on_surface(S2 @ R.T + t, bD)[1].mean(), _on_surface((T2[:4000] - t) @ R, bS)[1].mean()
        done.append((R, t, (float(a), float(b))))
    # its own surface on the CAD decides first: the CAD's inside, which no library part has, is most of the other half
    on = min(r[2][0] for r in done)
    near = [r for r in done if r[2][0] <= on * 1.05 + 1e-5]
    lo = min(sum(r[2]) for r in near)
    near = [r for r in near if sum(r[2]) <= lo * 1.05 + 1e-5]
    if tiebreak == "bbox":
        ext_t = np.ptp(dst_co, axis=0)
        diff = [float(np.abs(np.ptp(src_co @ R.T + t, axis=0) - ext_t).sum()) for R, t, _ in near]
        near = [r for r, d_ in zip(near, diff) if d_ <= min(diff) + 1e-3]
    return max(near, key=lambda r: np.trace(r[0]))


def _turn(ax, q):
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def _apart(poses, n, trace=2.997):
    """The first n of [(score, R, t)] that are really different poses (over about 3 deg apart)."""
    out = []
    for p in poses:
        if all(np.trace(p[1].T @ q[1]) < trace or np.linalg.norm(p[2] - q[2]) > 0.1 for q in out):
            out.append(p)
        if len(out) == n:
            break
    return out


_FITTED = {}  # (asset, triangles, tie-break) -> [(CAD points, fit)] of this process
FIT_STATS = {"fitted": 0, "from disk": 0, "copied": 0}


def _digest(*arrays):
    import hashlib
    h = hashlib.sha1()
    for a in arrays:
        h.update(repr(np.shape(a)).encode())
        h.update(np.ascontiguousarray(a).tobytes())
    return h.hexdigest()


def _taken(f):
    """True: the fit is on disk (perhaps another process of this run was on it and has just finished). False: ours to do."""
    import time
    os.makedirs(os.path.dirname(f), exist_ok=True)
    while not os.path.exists(f):
        try:
            os.close(os.open(f + ".claim", os.O_CREAT | os.O_EXCL))
            return False
        except OSError:  # claimed, or being removed right now
            try:
                if time.time() - os.path.getmtime(f + ".claim") > 180:  # its process died
                    os.remove(f + ".claim")
            except OSError:
                pass
            time.sleep(0.2)
    return True


def align(src_co, src_tri, dst_co, dst_tri, rng=None, tiebreak=None):
    """Returns (R, t, (mean src->dst, mean dst->src)) mapping src points onto dst (see align_all_pairs for the rules)."""
    if rng is not None or os.environ.get("SIMPLIFY_CLASSIC", "") == "1":
        return align_all_pairs(src_co, src_tri, dst_co, dst_tri, rng, tiebreak)
    import pickle
    dst_co = np.asarray(dst_co, float)
    lib = _digest(src_co, src_tri)
    shape = (lib, _digest(dst_tri), len(dst_co), tiebreak)
    for co, (R, t, ch) in _FITTED.get(shape, ()):
        if np.array_equal(co, dst_co):
            return R, t, ch
        Rm, tm = _kabsch(co, dst_co)
        if np.abs(co @ Rm.T + tm - dst_co).max() < 1e-5:
            FIT_STATS["copied"] += 1
            return Rm @ R, Rm @ t + tm, ch
    d = os.environ.get("SIMPLIFY_CACHE") or os.environ.get("SIMPLIFY_PLAN_DIR")
    f = os.path.join(d, "fits", _digest(src_co, src_tri, dst_co, dst_tri) + f"_{tiebreak}_v4.pkl") if d else None  # v3: count up when _fit changes
    if f and _taken(f):
        with open(f, "rb") as fh:
            r = pickle.load(fh)
        FIT_STATS["from disk"] += 1
    else:
        r = _fit(src_co, src_tri, dst_co, dst_tri, tiebreak)
        FIT_STATS["fitted"] += 1
        if f:
            tmp = f + f".{os.getpid()}"
            with open(tmp, "wb") as fh:
                pickle.dump(r, fh)
            os.replace(tmp, f)
            if os.path.exists(f + ".claim"):
                os.remove(f + ".claim")
    _FITTED.setdefault(shape, []).append((dst_co.copy(), r))
    return r


def to_matrix(R, t):
    M = Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            M[i][j] = R[i, j]
        M[i][3] = t[i]
    return M


def hp_points(blend, n=3000, seed=0):
    """Library-world vertices of the meshes in the asset file's excluded HP collection (the CAD the asset was built
    from), a fixed random sample of at most n; None when the file has no HP collection or it holds no mesh. The
    appended datablocks are removed again."""
    with bpy.data.libraries.load(blend, link=False) as (src, dst):
        if "HP" not in src.collections:
            return None
        dst.collections = ["HP"]
    col = dst.collections[0]
    obs = list(col.all_objects)
    pts = []
    for o in obs:
        if o.type == 'MESH' and len(o.data.vertices):
            co = np.empty(len(o.data.vertices) * 3)
            o.data.vertices.foreach_get("co", co)
            M = np.array(o.matrix_world)
            pts.append(co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3])
    mes = {o.data for o in obs if o.type == 'MESH'}
    for c in [col] + list(col.children_recursive):
        bpy.data.collections.remove(c)
    for o in obs:
        bpy.data.objects.remove(o)
    for m in mes:
        if m.users == 0:
            bpy.data.meshes.remove(m)
    if not pts:
        return None
    H = np.concatenate(pts)
    if len(H) > n:
        H = H[np.random.default_rng(seed).choice(len(H), n, replace=False)]
    return H


def exact_fit(H, dst_co, R0, t0, pivot, tol=1e-5, coarse=15, fine=40):
    """Exact pose of an asset whose HP collection holds the very CAD part it replaces: point-to-nearest-vertex ICP
    (no outlier rejection) of the HP points H onto the CAD vertices dst_co from seeds around (R0, t0): no flip and 180
    deg about the asset's X / Y / Z, each x 30 deg rolls about its Z, turned about pivot (asset space). Only the true
    pose converges to ~0; ICP on the low-poly asset can land a near-symmetric part rolled or turned end to end with a
    normal-looking fit error. Stops at the first seed under tol (m). Returns (R, t, p95 m, (flip, roll deg))."""
    from mathutils import Vector
    from mathutils.kdtree import KDTree
    kd = KDTree(len(dst_co))
    for i, v in enumerate(dst_co):
        kd.insert(Vector(v), i)
    kd.balance()

    def p95(R, t):
        return float(np.percentile([kd.find(Vector(x))[2] for x in H @ R.T + t], 95))

    def run(R, t, iters):
        for _ in range(iters):
            Q = np.array([kd.find(Vector(x))[0] for x in H @ R.T + t])
            R, t = _kabsch(H, Q)
        return R, t

    pivot = np.asarray(pivot, float)
    best = None
    for ax in (None, "X", "Y", "Z"):
        for rz in range(0, 360, 30):
            F = np.array(Matrix.Rotation(math.radians(rz), 3, "Z"))
            if ax:
                F = np.array(Matrix.Rotation(math.pi, 3, ax)) @ F
            R, t = run(R0 @ F, t0 + R0 @ pivot - R0 @ F @ pivot, coarse)
            d = p95(R, t)
            if best is None or d < best[2]:
                best = (R, t, d, (ax, rz))
            if d < tol:
                break
        if best[2] < tol:
            break
    R, t = run(best[0], best[1], fine)
    return R, t, p95(R, t), best[3]
