# Input types

What changes in the workflow depending on what you were handed. The inventory tells you most of it; confirm the rest
at intake. `$TK` below is the skill's `toolkit/` folder.

## Contents
1. Owner-imported `.blend` from an Onshape / SolidWorks glTF
2. `.glb` / `.gltf` you import yourself
3. STEP
4. The game's own FBX (normal flow, the default)
5. The game's own FBX as a drop-in (only when told)
6. Models built -Y up
7. Very large CADs: batched cleanup first
8. Merged sub-assemblies and fused vendor parts
9. Hand-made block-outs
10. Exports that merge every copy of a part into one mesh
11. Variants of one robot that need separate outputs

## 1. Owner-imported `.blend` from an Onshape / SolidWorks glTF (the common case)

- **Unwelded polygon soup.** Many glTF meshes have every triangle on its own three vertices. Anything that walks edges
  (tube walls, plate loops, hole plugging, island splitting) silently fails. Weld every mesh at 1 µm before analysis
  (`PRE_WELD_M = 1e-6`); custom normals survive.
- **Custom normals** are on every mesh and often broken: flat plates look crumpled. The QA "before" renders strip them.
  Never judge CAD shading from raw glTF normals.
- **Instancing.** Onshape exports share mesh datablocks between copies (work per datablock: unique tris drive the run
  time, not placed tris). SolidWorks exports give every object its own mesh: run `explode.py` first, which makes
  identical meshes share one datablock (one robot went 1,117 → 261 meshes).
- **Names.** Onshape: part names with Blender `.NNN` suffixes, `meshNNNN_mesh` datablocks, assembly empties at the
  world origin with every piece baked in world space (so module or asset frames must come from a key piece, not an
  empty). Generic names ("Part 40") cover unrelated parts in different sub-assemblies: key every override on the mesh
  datablock name. SolidWorks: `Part-<n>` style names and `defaultplastic.<n>` materials whose colour lives only in the
  Principled BSDF; treat those colours as uninformative.
- **Helpers.** Onshape "Origin / Reference Cube" markers hang 25–110 mm below the wheels: measure the floor first if you need them for that, then delete them, numbered copies included (owner, 2026-12-07); other helpers go to a REVIEW
  collection (and, if a floor occluder is used at all, set `FLOOR_Z` to the wheel contact plane; by default the
  underside is seen and there is no floor).
- **The owner's own simplified parts** carry Decimate → Smooth by Angle → WeightedNormal; keep them.
- **Draco-compressed glTF** decodes fine in Blender's importer; check once that flat faces are exactly planar before
  worrying about quantisation (they were).

## 2. `.glb` / `.gltf` you import yourself

When nothing provided is a `.blend`, import it yourself (owner, 2026-10-16); if the owner says they will import, wait.
Import with the default glTF
importer from an empty scene (`bpy.ops.wm.read_factory_settings(use_empty=True)` first), through `bl.sh` with a raised
`MEM` (a 250 MB glb needed ~6 GB; say so), save compressed, then check the up axis and the floor. ~30–60 s per 100 MB.
Set `save_version = 0` or check the output before rerunning, to avoid stray `.blend1` files. `"$TK/glb_import.py"` does
all of this and prints the counts and the world bbox.
- **A `.gltf` with external `.bin` buffers extracted on Windows can miss buffers**: files whose full path passes 260
  characters (long SolidWorks part names) are silently not extracted, and the import stops on "Missing resource".
  Check every `buffers[].uri` exists first; take the missing ones from the zip under short names next to a work copy
  of the `.gltf` whose other URIs point back at the source folder (the source stays untouched).
- **Time and memory follow the primitive count, not the file size.** Read the glb's JSON chunk first (a guarded
  `struct` + `json` read of the first chunk: nodes, meshes, accessors, primitives per mesh, materials, top meshes by tris).
  Onshape can write one primitive per B-rep face: a 680 MB glb with 271k primitives (8M tris) took 12 min at ~4.2 GB
  resident, and single meshes with tens of thousands of primitives took minutes each.

## 3. STEP

Blender has no STEP importer. `"$TK/step_import.py"` runs in a venv with OpenCASCADE bindings, `"$TK/step_build.py"` builds
the `.blend` the pipeline expects. Ask before installing (it downloads ~1.3 GB). On Windows the venv's programs are in
`Scripts\` instead of `bin/`.

```bash
V="<robot>/_work/occ_venv"; python3 -m venv "$V" && "$V/bin/pip" install cadquery-ocp      # Windows: "$V/Scripts/pip"
LOCK=0 MEM=6G guard.sh "$V/bin/python" "$TK/step_import.py" export "<robot>.step" "<robot>/_work/import/e050" 0.05 0.25
MEM=6G bl.sh --factory-startup --python "$TK/step_build.py" -- "<robot>/_work/import/e050" "<robot>.blend"
```

- Tolerances 0.05 mm linear / 0.25 rad angular gave ≥ 25 segments on any hole; meshing takes seconds, so try 2–3
  settings on a denser robot. A 458 MB STEP: read + transfer ~1 min, meshing 20 s, build ~1 min.
- Mesh names are deterministic (`m<part>s<solid>[c<style>]`), so config overrides can key on them. Identical geometry
  under other product names (copies "(1)", "v2", "(Mirror)") shares one mesh; write `LIB_RULES` for every product name.
- Multi-body parts become an empty with one child per solid. Unnamed products (`COMPOUND`, `SOLID`, `Body12`) take
  their assembly's name.
- STEP colour names lie ("ABS (White)" on a red colour): materials are named by the sRGB value.
- Check for bodies missing from the export: compare each part's size with its name (a "3.000in" flex wheel measured
  38 mm: only the fluted hub was exported). Keep what the CAD shows and note it in the summary.
- OCP 8 quirks: `TDF_LabelSequence` is `OCP.collections.Sequence_TDF_Label`; an XCAF document saved as XBF reopened
  empty (re-read the STEP); `node.LocalTrsf` needs `.Transformation()`.

## 4. The game's own FBX (normal flow, the default)

"Unless specifically told, assume it is not being replaced directly in unity." Treat the game's FBX like any other
source: import it with full names (`"$TK/fbx_import.py"`; the stock importer cuts names over 63 bytes to 55 chars + a
hash), simplify, deliver `<name> - simplified.blend`. New objects, library colours and dropped material slots are all
fine. Modifier stacks don't survive an FBX, so the owner's simplified parts can't be detected by their modifiers:
treat parts that already look simplified (belts or chains as ~260-tri loops) as already light.

## 5. The game's own FBX as a drop-in (only when told)

When the owner says the result will overwrite the game's FBX under an unpacked prefab (MeshFilters reference the FBX's
meshes by fileID), the contract is strict:

- **Keep**: every object name, mesh datablock name, mesh sharing, each mesh's material slot list (count and order, and a
  face in every slot: Unity drops empty submeshes and every later renderer material shifts), and node order. Unity names
  a shared mesh after the FIRST node of its own hierarchy walk and derives the fileID from that name; Blender's
  exporter sorts objects by name, so a plain export can rename shared meshes. Nothing may be added that the prefab
  should see (new objects never render).
- **Flow**:
  1. Full-name import → `game_restore.py dump` → read the prefab with `git show` (MeshFilters → meshes, Rigidbody +
     joints → moving groups, renderer materials → panels clear only in game, objects the prefab never draws → a
     see-through `"notgame"` group).
  2. **Round trip of the untouched import first**: `fbx_dropin.py export` with `FBX_OPTS` (units: a game FBX may have
     UnitScaleFactor 100) and `FBX_ORDER=<game fbx>` → `fbx_dropin.py compare` clean (`first_model_diffs` 0) → the
     **Unity probe** (`"$TK/unity_probe/"`: a throwaway Unity project imports the FBX with the game's `.meta` and checks
     every prefab mesh reference) with 0 problems. Blender-side compares once passed while 19 prefab mesh references
     were broken in Unity.
  3. Every run: pipeline → implode → phase3 → `game_restore.py restore` (library materials onto the CAD's slots by
     CIELAB nearest colour; per-face mapping painted stripes) → export → compare → probe. Check `restore.json` split
     meshes and face counts after every restore (an exploded duplicate once emptied its visible twin).
  4. Deliver the `.blend` (live shading stack) AND the drop-in FBX (shading baked once per shared mesh; Blender's
     export with Apply Modifiers gives every modified object its own renamed mesh), plus an export-ready baked
     `.blend` if the owner exports themselves. REVIEW objects are left out of the FBX (owner rule): give their prefab references
     `game_remake.py` placeholders (step 5) in the same export.
  5. After the owner deletes REVIEW objects: back up, diff, `game_remake.py` (deleted objects come back as placeholder
     meshes when no kept object shares their mesh), put back deleted FIRST users of still-shared meshes in the export
     source, re-export, compare, probe. Never export the owner's edited file directly.
- `verify.py` exports with default settings: a smoke test only, not proof for a drop-in.

## 6. Models built -Y up

Some Onshape robots come in standing on their side (wheels at y = 0). The pipeline needs Z up (floor = min z, compare
views): run everything on a work copy where ONLY the root empty is rotated -90° about X, restore the root's exact
rotation (mode and quaternion) in the deliverable, and compare every object's world matrix with the ORIGINAL import
(`"$TK/tfcheck.py"`, 0.0 deviation). Objects the run adds must sit under the root. `VIEWS` and `LIB_NUDGE_MM` are in the
work frame. Deliver in the source's orientation.
- **No root to turn** (every object unparented): `"$TK/zup_root.py" make` puts everything under a new `_zup_root` turned
  +90° about X (+Y up becomes +Z up); `zup_root.py restore` (or the same steps in the assemble script) sets the root back
  to identity, unparents every child with its world matrix and removes the root, before verify/tfcheck. Run prep.py
  (names, matrices, materials) on the source frame first, so `tf_src.json` is the source's.

## 7. Very large CADs: batched cleanup first

Several million unique tris, or single meshes over ~1M: run Phase 1 before the pipeline.

```bash
python3 "$TK/run.py" cleanup "<dir>/<robot>.blend" [--cap 1000000]        # several batches at once, sized to the free memory
LOCK=1 MEM=6G guard.sh python3 "$TK/cleanup/run_phase1.py" "<dir>/<robot>.blend" [--cap 1000000] [--alone 500000]   # one by one, for little memory
```

- `cleanup/plan.py` hashes local geometry + materials into unique units and packs them into batches of ≤ 1M unique
  tris (a unit over 500k gets a batch alone). Each batch runs in its own Blender process (on the source when
  they run side by side, joined at the end; one by one on the latest checkpoint):
  Merge by Distance at 0.01 mm (never above ~0.05 mm: thin parts collapse), Limited Dissolve ≤ 5° delimiting materials,
  no boundary dissolve, custom normals cleared; compressed checkpoint + `progress.json` (resumable); renders of the 5
  largest meshes; world bboxes unchanged.
- Timings: 19M tris in ~3 min with RAM free; with RAM starved, one batch went from 7 s to 160 s. Merge by Distance is
  the slow step (a 2M-tri swerve module alone took ~650 s). Peak 2–4 GB per batch.
- Deliver `<name> - cleaned.blend` too, and report original → cleaned → simplified.
- Uncompressed GB-size checkpoints written back to back pushed a RAM-starved machine into I/O wait: compress them.
- A runner that deleted its own old checkpoints was blocked by the safety check: keep them, clean up at the end.
- The runner's own free-RAM gate (3.5-4.5 GB + 2 GB) can block a small machine forever even though batches of
  ~1M unique tris peak at 1.1-1.5 GB: `PHASE1_NEED_GB=1.5` lowers it; the guard's cap and RAM check still apply.
- SolidWorks exports with every copy as its own node: 7.2M "unique" glTF tris were only 1.86M once Phase 1 hashed
  identical geometry, and the whole cleanup took under a minute.

## 8. Merged sub-assemblies and fused vendor parts

- **One mesh holding hundreds of islands and dozens of materials is an assembly** (a whole swerve module, a gearbox +
  motor). `EXPLODE` it into `<object>~NNN` pieces before the pipeline and `implode.py` them back after (name, parent,
  transform kept). Library fits on assemblies need the pieces.
- **Vendor solids fused into one body** (a swerve turret or housing): split by connected islands only. Splitting by
  colour gives open shells that the lathe closes into pucks. What stays fused gets a Collapse chosen by render error.
- **A whole vendor swerve module fused into one mesh** (SolidWorks: housing, wheel, turret, gears in one 55k-tri
  body with 20 islands, motors separate): `EXPLODE` its part name, give each module empty its own group, and fit the
  library module with `module_fit.py` (corners = frame corners, `frame_top_z` = rail top, `vendor` = the fused part's
  name, `skip` the motors, `skip_target` the corner block and its screws). The library MK5n fitted at 0.05-0.09 mm
  median; `place` replaced the pieces and kept the corner blocks.
- **Gearbox + motor in one mesh**: `LIB_COMBOS` fits the motor to the best of the 6 largest islands and the gearbox to
  the rest.
- **Motors exported as many loose pieces** (33 for one motor): group them by touching bounding boxes (union-find), not
  by name, then fit as one point cloud (`LIB_ASSEMBLIES`).

## 9. Hand-made block-outs

A fused, single-sided, unwelded block-out mesh per module: raw islands are half-cylinders and C-strips, and a global
weld fuses neighbours into blobs. What works: raw islands; islands whose extents are all < 25 mm and whose bboxes touch
(within 0.02 mm) clustered into one part by union-find; each part welded on its own; per-part pipeline with builders for
flat single-sided sheets, open hole walls and open revolves (anything open that isn't a clean revolve stays as it is:
the lathe closes open pockets into plugs); joined back into the same mesh. Render QA with `CULL=both`.

## 10. Exports that merge every copy of a part into one mesh

Seen on an Onshape glTF: no hierarchy at all (every node a root mesh), each node one CAD body with ALL its copies baked
in world space (one mesh holds all 99 copies of a screw; one holds all 15 motor housings), world bboxes spanning the
robot, and one primitive per B-rep face. The pipeline works per mesh, so nothing can be planned until the copies are
pieces of their own.
- **Flow**: `glb_import.py` → Phase 1 (if large) → `prep.py` with no `EXPLODE` (writes the welded copy) → `zup_root.py
  make` if it stands on +Y → `"$TK/explode_inst.py"` (`EXPLODE_ALL`) → `vis.py` → `pipeline.py` → post steps on the
  exploded file → `implode.py` → `phase3.py` → assemble (frame restore).
- **Instancing**: the exporter tessellates every copy separately, so copies don't share vertex order (an exact
  vertex-order match found 9 copies of 2,727 pieces). `explode_inst.py` matches by shape instead (materials, area,
  PCA eigenvalues, then PCA alignment + ICP and a two-way vertex-to-surface check ≤ 0.05 mm): 648 copies shared, 2,079
  meshes left; 0.2 mm would have found only 143 more. It is also what keeps a screw's copies identical in the result.
- **Object count**: pieces + the emptied parents count against `vis.py`'s 4,095 ids (2,727 + 953 fitted).
- **Moving groups have to come from positions** (no hierarchy): `group_of` on the piece's world bbox centre against
  measured regions (module corners from the wheel centres, everything in front of the front rail = intake, a cylinder
  around a tower), checked with a render coloured by group before vis.
- **Library swaps of electronics and motors** are multi-piece: every solid of a motor or controller is its own node,
  holding all its copies. `LIB_ASSEMBLIES` with a `groups` function that picks an anchor piece per copy (by face count
  or PCA extent: local `dimensions` of a piece at an angle read short) and adds every selected piece within ~1.5 motor
  radii of the nearest anchor.
- **Swerve modules have no empties**: fit the library module per corner group (`"$TK/module_fit.py"`, `MODULE_FIT`).
- **QA at piece level**: render_pairs `before` on the exploded CAD and `after` on the pre-implode result (same object
  names); libcheck, hexcheck, zfight and capvis the same way; robot views on the final file. The final file's objects
  are the merged bodies again: per-object crops of them are meaningless.
- Welding (the 1 µm prep weld, Phase 1's Merge by Distance) joins copies whose faces touch exactly into one island: a
  2 in wide compliant wheel with a seam round its middle may be two stacked 1 in wheels. Check the vendor width before
  choosing a library size (two 1 in library wheels or one 2 in wheel look the same from outside).

## 11. Variants of one robot that need separate outputs

Two exports of the same robot with a few different parts (a shooter and a passer version), each wanting its own
deliverable:
- **Diff the exports before importing**: node names by tree path, node transforms, and per-mesh signatures (vertex count,
  min corner, material per primitive) straight from the glTF JSON. One pair differed only in 7 copies of one part, one
  moved collar and a few meshes that Onshape tessellated differently (same part, other vertex counts).
- **One config for both, one work folder per variant** (`_work/<variant>/`: prep, vis, before renders, runs). Develop
  the config on one variant (runs, review rounds, decisions), then run the identical config on the other and diff the
  two results per part: only the expected parts may differ.
- Differently tessellated copies of a part get different mesh names: mesh-keyed rules (`LIB_RULES` on `meshNNN_mesh`,
  `FORCE_METHOD`) need every name, and those names can differ between the variants' exports; key on part names where
  possible and check each variant's report for misses.
- Decisions are made once and apply to both; each deliverable gets its own review folder.
