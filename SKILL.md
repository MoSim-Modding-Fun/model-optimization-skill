---
name: simplify-robot-model
description: Turns a CAD robot (Onshape/SolidWorks .glb/.gltf, STEP, an imported .blend, or a game's own FBX) into a low-poly, game-ready model for MoSimulator (Unity) with the bundled Blender toolkit and the team asset library (github.com/MoSim-Modding-Fun/Asset-Library). Use whenever someone wants a robot or mechanism CAD simplified, decimated, "optimized", made lighter or cheaper to render, cleaned up for Unity, or turned into a drop-in replacement for a robot prefab, and whenever a swerve module, wheel, motor, camera or other part should become a library asset, even if they only say "do the next robot", "here's the new CAD", "make this model cheaper" or "simplify all files in this folder".
---

# Robot model simplification (MoSimulator)

Goal: a CAD robot as cheap to render in Unity as possible **without visible quality loss**, in the owner's house style. A job takes hours: inventory, 3-10
pipeline runs, checks, a review. The expensive mistakes so far came from guessing where a measurement would have settled it, from widening or narrowing what was
asked, and from processes that ran out of memory.

`$SKILL` = this folder, `$TK` = `$SKILL/toolkit` (Blender scripts), `$S` = `$SKILL/scripts` (resource guard). The references are long: read a file, or only the
sections you need, when a step points there.

```bash
python3 "$S/ref.py"                      # every reference file and section, with sizes
python3 "$S/ref.py" gotchas 5 6          # sections 5 and 6 of references/gotchas.md
python3 "$S/ref.py" find "hex.*bore"     # where the references mention it (regex)
```

## Ground rules

1. **Assume what the files, measurements and house rules settle.** Owner: "This should not be asked it should be assumed" and, later, "do not ask me
   questions". State assumptions in the plan, keep going, list them again at the end. Look trade-offs get the documented default and are reported at the end.
   Ask at the moment only for: anything irreversible or outward-facing (deleting, writing into a Unity project or a repo you don't own, committing, pushing,
   downloading), a real blocker (no usable source, or two readings that make different jobs), and a request you think is wrong (say so plainly).
2. **Do exactly what was asked.** "Every X" means every X; "a cap for this motor" doesn't mean every motor.
3. **Never modify the source file.** Work on copies, outputs next to it. If the owner edited an earlier output: back it up, diff it against your last delivery, keep
   their changes and never restore what they removed.
4. **Never delete parts; never export REVIEW.** Hidden, duplicate, barely visible and library-replaced parts go into `REVIEW - …` collections that stay in the
   `.blend`, excluded from the view layer, so no FBX you or Blender write contains them. (Onshape origin and reference cubes are helpers: delete them.)
5. **Every process goes through the guard**: Blender, Python helpers, big greps, parsers, Unity, even a 2-second `--python-expr`. `"$S/bl.sh" <blender args>` for
   Blender, `"$S/guard.sh" <cmd>` for the rest; `run.py` guards itself. The guard's RAM check is never removed or loosened.
6. **Working files on disk, not `/tmp`** (on Linux `/tmp` and scratchpads may be RAM): the robot's `_work/`.
7. **The toolkit and library are shared.** Check ListAgents and git status before editing a shared script, announce it, never overwrite others' work.
8. **Git**: commit or push only with an OK, no "Co-Authored-By: Claude" trailer.
9. **Not a drop-in** unless the owner says the result replaces the game's model directly.
10. **The last line of a finished job is `SIMPLIFICATION DONE`** (owner's request).

## First job on a machine

Paths come from `~/.config/simplify-robot-model/config.json` (written by `python3 "$SKILL/install.py"`) or environment variables (`"$TK/paths.py"`): `asset_library`,
`robot_config_dirs` (your `r<name>.py` files), `robots_root`, `library_maintainer`, `blender`. Needs Blender 5.x, Python 3.8+, ImageMagick 7, git + git-lfs. On Windows
use Git Bash and `python`; details for Windows, macOS and a Linux server: runs-and-delivery §2.

`library_maintainer: true` is the owner: rulings apply as stated. Anyone else: the rulings are the house style (they may override them), no git commands
that change the asset library, hand new assets over. If the config doesn't say, ask.

## Workflow

| Step | Do | Read |
|---|---|---|
| 1 Intake | Look first (file, folder, earlier outputs and owner edits, robot config, other sessions), then assume | intake; owner-rules |
| 2 Setup | `<robot folder>/_work/`, one sub-folder per run; asset library present and current, `ls Components/` before deciding a part has no match; robot config from `"$TK/robots/rexample.py"` or the closest one (prep needs it) | input-types (your type); asset-library 1-3; runs-and-delivery 1-2 |
| 3 Inventory, plan | Not a `.blend`? Import it to `_work/source.blend` first (input-types 2-4). `ROBOT=<name> "$S/bl.sh" "<source>.blend" --python "$TK/prep.py" -- "<_work>"`, then the inventory below; show the plan and keep going | |
| 4 Config | Fill `r<name>.py`; keep the template's defaults | toolkit 3 |
| 5 Runs | `run.py` (below), diff every run, fix, rerun | toolkit 1-2; gotchas (your part types); colours |
| 6 QA | Automated checks, your own look at every pair, then fresh reviewers | qa |
| 7 Decisions, 8 deliver | Below | runs-and-delivery 4-7 |
| New library asset | Only when nothing in the library fits | building-assets |

**3. Inventory** (guarded script): objects, unique meshes, tris placed and unique, units and up axis, the floor (helper cubes below the wheels → `FLOOR_Z`), hierarchy and
naming, transparent materials, the owner's modifier stacks, unwelded soup, box-section sizes, the heaviest meshes with renders of the top ~40, every motor and
electronics part with its size and candidate library match, and the lowest points (ground contact: keep the CAD).
The plan shows: totals, biggest offenders, method per group of parts, every library swap (and what has no match), kept identity features, run time,
the cleanup plan for a very large CAD, and an "Assumed" list. Then run without waiting for approval; the owner corrects it if needed.

**4. Config**: `part()`, `group_of()`, `SEE_THROUGH_GROUPS`, `LIB_RULES` (asset **object** names, not folder names), `KEEP_AS_IS`, `EXPLODE`, `FLOOR_Z`, `FORCE_METHOD`
(keyed on mesh datablock names), `VIEWS`.

**5. Runs**: `python3 "$TK/run.py" vis+before "$W" --robot <name>` once, then `… run.py pipeline+qa "$W" runN --robot <name>`. It runs everything after prep (visibility,
pipeline, implode, phase 3, post steps, colours, QA), with several Blenders at once and only for the parts that changed. Call it directly with the Bash tool's
`run_in_background` and wait for its notification, never with a `pgrep -f` loop. Never edit a script while it runs. Between runs, try fixes on 1-5 parts with
a small script and patch small changes into the finished file. After every run: `"$TK/rundiff.py"` against the previous one.
Colours: photos first, then `_work/colours.json`; every visible part gets a library finish by name, colour and material; belts and pulleys always their timing
finishes; guesses go on a numbered sheet the owner can answer.

**6. QA**: run every check of qa §2 after each run (`run.py qa` covers only part of them) and fix what it finds before anyone reviews. Then look at every pair yourself. Then one round of 1-2 fresh
no-context reviewers, a slice each, with the brief in qa §3. Verify each claim before fixing (about a third are false). Review again only the parts you changed and any
slice that had a HIGH finding; done when no HIGH and no real MEDIUM is left.

**7. Decisions**: every look-changing default is one decision: options, triangle cost of each, in-context images with the same cameras, a recommendation (the lighter
option when the difference only shows close up, the look-keeping one for identity features, a library asset that fits even if heavier). Deliver the recommended option and report all of them in the final
message with images and how to switch. Offer them as questions only when the owner says they have time for decisions. Restate the mapping of a terse answer in one line.

**8. Deliver**: `<name> - simplified.blend` (all source objects with names, parents, transforms; REVIEW collections; live shading stack; self-contained) and
`<name> - review/`; `- cleaned.blend` for very large CADs; a drop-in FBX only for a drop-in. Final message: numbers, decisions, new library assets, leftovers, what waits
on the owner, the reminder **"Unity: set the model's Normals import setting to Import"**, scratchpad cleared, `SIMPLIFICATION DONE`.

**9. Keep the skill current**: a new lesson goes in as one that stands on its own, without robot names or team numbers (runs-and-delivery §8). Shared-toolkit default
changes stay opt-in until tested on more than one robot.

## Memory and other jobs

The owner's machine: ~31 GB RAM with zram swap (also RAM), 24 threads, often several robot sessions. Memory pressure there once killed the whole Claude app, because
processes without their own scope count against it.

- `bl.sh` takes the lock, a 4 GB cap and 8 threads (`LOCK=0 MEM=2G` for short checks). Raise `MEM` only when `python3 "$TK/sysmem.py"` shows room. The guard waits until
  the job fits with at least 15 % of RAM free and swap at most 40 %, holds off at IO pressure over 50 %, and kills the job above 90 % RAM or 60 % swap (Windows: 97 % of the commit limit).
- Helper scripts are files in `_work/`, not heredocs, so a rerun is the same command. Bound every loop that trusts a count read from a file. Filter output before printing.
- For anything the guard doesn't cover (waking a session, a big build elsewhere), wait while less than ~30 % of RAM is available. Wake other sessions one at a time and archive
  advisors again before the next.
- When the owner names another session's work as the priority, a simplification yields to it: runs-and-delivery §2, "Yielding".

## References

[intake](references/intake.md) (what to assume, what to ask) · [owner-rules](references/owner-rules.md) (every ruling in the owner's words, decision defaults) ·
[input-types](references/input-types.md) (glTF, STEP, game FBX, drop-ins, -Y up, very large CADs, merged parts) · [asset-library](references/asset-library.md) (finding and
swapping assets, orientation, git policy) · [building-assets](references/building-assets.md) (new modules, wheels, cameras, motors, kit parts) ·
[colours](references/colours.md) (photos, finishes, bumpers and lettering, colour sheet) · [toolkit](references/toolkit.md) (commands, pipeline, config knobs, scripts) ·
[qa](references/qa.md) (checks, reviewer brief, false positives) · [runs-and-delivery](references/runs-and-delivery.md) (safe runs, platforms, decisions, deliverables, git) ·
[gotchas](references/gotchas.md) (lessons per part type and tool)
