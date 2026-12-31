# Point-sampled coplanar overlap (z-fighting) between different objects (qa.md: never plane offsets). Area-weighted samples
# on every visible object's faces (REVIEW collections and render-hidden objects skipped); a sample counts when ANOTHER
# object's face lies within 0.05 mm of it, facing the same way within 1.8 deg. Run it on the result
# first, then on the CAD for the listed pairs only: pairs that overlap in the CAD too are the CAD's own z-fights.
#   blender -b <run>/final.blend --python zfight.py -- <run.json> [samples per object]
#   ZF_RUN=<run.json> blender -b "<source or exploded>.blend" --python zfight.py -- <cad.json> [samples per object]
# run.py qa does both (zf.json, zf_cad.json). Exploded pieces count as the body they came from when the run lists bodies.
# Output: [[object A, object B, overlap area mm2 (estimate), samples], ...] largest first; with ZF_RUN it prints
# the pairs that are new or at least twice the CAD's overlap ("ZF new"). A pair of 1-4 samples is a few mm2: look at it in
# context before fixing. Fixes seen: LATHE_INSET for lathe end faces, "keep" for parts the rebuild made coplanar with a
# shaft, EXTRA_DUPLICATES for coincident CAD twins, a 0.3 mm shift of a library mesh off a mounting face.
import bpy, sys, os, json, math, collections, random
import numpy as np
from mathutils import Vector
from mathutils.bvhtree import BVHTree
a = sys.argv[sys.argv.index("--") + 1:]
out = a[0]; NS = int(a[1]) if len(a) > 1 else 400
run = json.load(open(os.environ["ZF_RUN"], encoding="utf-8")) if os.environ.get("ZF_RUN") else None
want = {n for r in run for n in r[:2]} if run is not None else None
dg = bpy.context.evaluated_depsgraph_get()
review = {c.name for c in bpy.data.collections if c.name.startswith("REVIEW")}
V, F, owner, objs, nv = [], [], [], [], 0  # numpy per object: a whole robot in Python lists runs into the memory cap
for o in bpy.data.objects:
    if o.type != 'MESH' or o.hide_render or any(c.name in review for c in o.users_collection):
        continue
    name = o.name
    if want is not None and name not in want:
        name = o.get("piece_of", name)
        if name not in want:
            continue
    ev = o.evaluated_get(dg); m = ev.to_mesh(); m.calc_loop_triangles()
    n = len(m.loop_triangles)
    if not n:
        ev.to_mesh_clear(); continue
    co, tri, ar = np.empty(len(m.vertices) * 3), np.empty(n * 3, np.int64), np.empty(n)
    m.vertices.foreach_get("co", co); m.loop_triangles.foreach_get("vertices", tri); m.loop_triangles.foreach_get("area", ar)
    ev.to_mesh_clear()
    M = np.array(o.matrix_world)
    co = co.reshape(-1, 3) @ M[:3, :3].T + M[:3, 3]; tri = tri.reshape(-1, 3)
    V.append(co); F.append(tri + nv); owner.append(np.full(n, len(objs))); objs.append((name, co, tri, ar))
    nv += len(co)
area, n_hit = collections.Counter(), collections.Counter()
if objs:
    owner = np.concatenate(owner)
    bvh = BVHTree.FromPolygons(np.concatenate(V).tolist(), np.concatenate(F).tolist())
del V, F
rng = random.Random(0); cos_lim = math.cos(math.radians(1.8))
for oi, (name, co, tri, ar) in enumerate(objs):
    tot = ar.sum()
    if tot <= 0:
        continue
    k = min(NS, max(20, int(tot * 1e6 / 4)))  # ~1 sample per 4 mm2, capped
    for ti in np.random.default_rng(oi).choice(len(tri), size=k, p=ar / tot):
        p0, p1, p2 = (Vector(co[i]) for i in tri[ti])
        n = (p1 - p0).cross(p2 - p0)
        if n.length < 1e-15:
            continue
        n.normalize()
        u, v = rng.random(), rng.random()
        if u + v > 1:
            u, v = 1 - u, 1 - v
        p = p0 + (p1 - p0) * u + (p2 - p0) * v
        for _, nrm, fi, d in bvh.find_nearest_range(p, 5e-5):
            other = objs[owner[fi]][0]
            if other != name and nrm.dot(n) > cos_lim:
                key = tuple(sorted((name, other)))
                area[key] += float(tot) / k; n_hit[key] += 1
                break
res = sorted(([*k, round(v * 1e6, 1), n_hit[k]] for k, v in area.items()), key=lambda r: -r[2])
if run is None:
    for r in res[:40]:
        print("ZF", r, flush=True)
else:
    cad = {tuple(r[:2]): r[2] for r in res}
    for r in run:
        if cad.get(tuple(r[:2]), 0.0) < 0.5 * r[2]:
            print("ZF new", r, "CAD", cad.get(tuple(r[:2]), 0.0), flush=True)
with open(out, "w", encoding="utf-8") as f:
    json.dump(res, f, indent=0)
print("ZF objects", len(objs), "pairs", len(res), flush=True)
