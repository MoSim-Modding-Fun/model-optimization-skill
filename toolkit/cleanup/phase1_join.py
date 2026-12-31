# Joins the cleaned meshes of parallel Phase 1 batches into the robot (run_phase1.py --jobs calls it).
#   blender -b <source.blend> --python phase1_join.py -- plan.json <work dir> <out.blend>
import bpy, sys, os, json
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import clean_core as cc
PLAN, WORK, OUT = sys.argv[sys.argv.index("--") + 1:][:3]
bpy.context.preferences.filepaths.save_version = 0
own = {k: set(getattr(bpy.data, k)) for k in ("meshes", "materials", "images", "textures", "node_groups")}
n = 0
for b in json.load(open(PLAN)):
    leads = [u["lead"] for u in b["units"]]
    with bpy.data.libraries.load(os.path.join(WORK, f"b{b['batch']:02d}.meshes.blend"), link=False) as (src, dst):
        missing = set(leads) - set(src.meshes)
        assert not missing, f"batch {b['batch']} lacks {len(missing)} meshes: {sorted(missing)[:3]}"
        dst.meshes = list(leads)
    for u, m in zip(b["units"], dst.meshes):
        for name in [u["lead"]] + u["copies"]:
            cc.copy_geometry(m, bpy.data.meshes[name])  # the appended copies got other names
            n += 1
    for m in dst.meshes:
        bpy.data.meshes.remove(m)
for k in ("materials", "images", "textures", "node_groups"):  # copies that came along with the meshes
    for x in [x for x in getattr(bpy.data, k) if x not in own[k]]:
        getattr(bpy.data, k).remove(x)
assert set(bpy.data.meshes) == own["meshes"]
bpy.ops.wm.save_as_mainfile(filepath=OUT, copy=True, compress=True)
print("P1 JOINED", n, "meshes,", sum(cc.tris(o.data) for o in bpy.context.scene.objects if o.type == 'MESH'), "scene tris", flush=True)
