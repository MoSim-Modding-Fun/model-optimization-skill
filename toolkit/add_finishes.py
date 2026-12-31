# Puts the finishes robots needed and the library lacks ("extra" in finishes.json) into a small library file of their own,
# in the same asset catalog. The library's RobotMaterials.blend is only read: it may come from a newer Blender, and saving
# it from an older one loses data. The library's maintainer can append them to the main file.
#   blender -b --factory-startup --python add_finishes.py -- "<library>/Materials/RobotMaterials - added finishes.blend"
import json
import os
import sys

import bpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import paths  # noqa: E402

out = sys.argv[sys.argv.index("--") + 1]
assert os.path.abspath(out) != os.path.abspath(paths.robot_materials()), "never the library's own file"
with open(os.path.join(HERE, "finishes.json"), encoding="utf-8") as f:
    extra = {k: v for k, v in json.load(f)["extra"].items() if k != "about"}
bpy.ops.wm.read_factory_settings(use_empty=True)
with bpy.data.libraries.load(paths.robot_materials(), link=False, assets_only=True) as (a, b):
    have = set(a.materials)
    b.materials = list(a.materials)[:1]
like = b.materials[0]
catalog = like.asset_data.catalog_id
for m in list(bpy.data.materials):
    bpy.data.materials.remove(m)
added = []
for n, v in extra.items():
    if n in have:
        continue
    m = bpy.data.materials.new(n)
    m.use_nodes = True
    b = next(q for q in m.node_tree.nodes if q.bl_idname == 'ShaderNodeBsdfPrincipled')
    b.inputs["Base Color"].default_value = (*v["rgb"], 1)
    b.inputs["Metallic"].default_value = v.get("metal", 0.0); b.inputs["Roughness"].default_value = v.get("rough", 0.5)
    b.inputs["Alpha"].default_value = v.get("alpha", 1.0)
    m.diffuse_color = (*v["rgb"], v.get("alpha", 1.0)); m.metallic = v.get("metal", 0.0); m.roughness = v.get("rough", 0.5)
    m.use_fake_user = True
    m.asset_mark()
    m.asset_data.catalog_id = catalog
    m.asset_generate_preview()
    added.append(n)
bpy.data.orphans_purge(do_local_ids=True, do_linked_ids=True, do_recursive=True)
print("FINISHES in the library:", len(have), " added in", os.path.basename(out), ":", len(added), added, flush=True)
bpy.context.preferences.filepaths.save_version = 0
bpy.ops.wm.save_as_mainfile(filepath=out, compress=True)
