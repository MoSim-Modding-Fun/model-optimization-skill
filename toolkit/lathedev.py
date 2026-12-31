# Two-way surface deviation (p95, mm) between each CAD piece and its rebuilt piece, per unique mesh, for lathe / hex
# rebuilds (or the methods given). Run on the exploded CAD with the run's piece file:
#   bl.sh exploded.blend --python lathedev.py -- <run>/simplified_exploded.blend <run>/report.json <out.json> [methods,comma]
# Second number = rebuilt surface far from the CAD (material ADDED): > ~3 mm on a part flags a non-round part that was
# lathed (notched spacers, bolt-hole flanges, a bent bracket made into a hex prism). First number = CAD surface far from
# the rebuild (features removed): high on pulleys (teeth) and hex shafts (bores) by design.
import bpy, sys, json, bmesh
import numpy as np
from mathutils.bvhtree import BVHTree
a = sys.argv[sys.argv.index("--") + 1:]
simp, rep, out = a[:3]
meths = set((a[3] if len(a) > 3 else "cylinder rebuild,hex prism (6 sides)").split(","))
rows = [r for r in json.load(open(rep))["rows"] if r["method"] in meths and not r["review"]]
names = {r["object"] for r in rows}
with bpy.data.libraries.load(simp) as (src, dst): want = [n for n in src.objects if n in names]; dst.objects = list(want)
new = {n: o for n, o in zip(want, dst.objects) if o}
def pts(me, n=400):
    bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.triangulate(bm, faces=bm.faces)
    tri = np.array([[v.co[:] for v in f.verts] for f in bm.faces]); bm.free()
    if not len(tri): return np.zeros((0, 3))
    ar = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    idx = np.random.default_rng(0).choice(len(tri), n, p=ar / ar.sum())
    u, v = np.random.default_rng(1).random((2, n)); m = u + v > 1; u[m], v[m] = 1 - u[m], 1 - v[m]
    t = tri[idx]; return t[:, 0] + u[:, None] * (t[:, 1] - t[:, 0]) + v[:, None] * (t[:, 2] - t[:, 0])
def tree(me):
    bm = bmesh.new(); bm.from_mesh(me); t = BVHTree.FromBMesh(bm); bm.free(); return t
res = {}; done = set()
for r in rows:
    o = bpy.data.objects.get(r["object"]); n = new.get(r["object"])
    if not o or not n or o.data.name in done: continue
    done.add(o.data.name)
    pa, pb = pts(o.data), pts(n.data)
    if not len(pa) or not len(pb): continue
    ta, tb = tree(o.data), tree(n.data)
    d1 = [(tb.find_nearest(p)[3] or 0) for p in pa]; d2 = [(ta.find_nearest(p)[3] or 0) for p in pb]
    res[o.data.name] = [r["part"], r["method"], round(float(np.percentile(d1, 95)) * 1000, 2), round(float(np.percentile(d2, 95)) * 1000, 2)]
json.dump(res, open(out, "w"), indent=0)
bad = sorted(res.items(), key=lambda kv: -max(kv[1][2], kv[1][3]))
for k, v in bad[:40]: print("LD", k, v)
