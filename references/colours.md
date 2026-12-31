# Colours

Every visible part ends up with a named finish from the asset library, chosen from evidence, and the shapes never change.
One script does it on every robot (`toolkit/colour.py`); what is special about a robot is a short list,
`_work/colours.json`. `run.py` applies that list on every run, before any picture is taken.

## Contents
1. Order of work
2. Photos first
3. The colour list
4. Which finish: name, colour and material
5. Reading a colour off a photo
6. Bumpers, numbers and lettering
7. Showing it to the owner
8. A delivered file
9. Unity
10. Mistakes behind these rules

## 1. Order of work

```bash
# first list, with the CAD's colours, the biggest first, and what the CAD lacks (bumpers, net, wires, ...)
LOCK=0 MEM=3G "$S/bl.sh" "$W/run1/phase3.blend" --python "$TK/colour.py" -- draft "$W/colours.json"
# photos into $W/photos (section 2), then fill in the list (section 3)
python3 "$TK/run.py" colour "$W" run1 --robot <name>                       # ~10 s, writes run1/ready.blend
LOCK=0 MEM=3G "$S/bl.sh" "$W/run1/coloured.blend" --python "$TK/coloursheet.py" -- "$W/run1/colours.report.json" "$W/colour"
python3 "$TK/colours.py" answer "$W" "12 is red, 14 and 15 are black anodized"      # the owner's answer -> colours.json
```

`colour.py` ends with exit code 3 when something needs a look: a part without a finish, a clear finish that is not
see-through, a library finish that was changed, a shape that moved. The file is saved either way; read the PROBLEM lines.

## 2. Photos first

Collect them during intake and keep them in `_work/photos/` with the address of each in `sources.txt`. In this order,
stopping when most visible parts are covered:

1. **The team's technical binder** (Chief Delphi, the team's own site). `pdf_photos.py` pulls the pictures out of a PDF.
2. **Behind the Bumpers** or a reveal video: still frames at moments when the robot is turned.
3. **The team's social accounts, then The Blue Alliance's** media page of that year.

Check the year and that it is that robot: teams reuse a look, search results mix seasons, and a practice robot can have
other colours. A download needs the owner's OK (SKILL.md, ground rule 1) unless they asked for photos.

## 3. The colour list

The header of `colour.py` explains every key. What matters:

- **Part names, never list numbers or areas**: numbers change from run to run. Generic names ("Part 1") also need the
  CAD colour, a parent, the size or the exact object names.
- **Who decides, first match wins**: a parts rule > belt / pulley > a library part's own finish > the part type > a finish
  written in the name ("Black Oxide") > the CAD colour table > the closest library finish.
- **Belts get `Timing - HTD Belt` and pulleys `Timing - Pulley`**, on every robot, whatever the CAD says (owner ruling). Pulley
  plates, guards, spacers and supports are not pulleys. **Names miss some**: vendor numbers, "Part 17", typos. Look through
  the CAD pictures of round parts whose name says nothing (a contact sheet) for belt teeth, and add those by name.
- **Say where each colour comes from** (`from`): `photo` only for a part you saw in a photo, `owner` only for what they said,
  `delivered` for what an earlier file had. A CAD colour checked on one part counts as "CAD colour" on the others.
- **At most about 24 finishes** per robot: look-alikes merge inside one material family only. Black rubber never becomes
  black plastic.
- **A library finish is never redefined.** A colour the library lacks gets a name of its own under `finishes`; one that
  several robots need goes into `extra` in `finishes.json` and, with `add_finishes.py`, into the library.
- To keep a hand-coloured file: `colour.py learn` turns it into a list (then read the rules it made: an old mistake is
  learned too, for example a pulley in aluminium).

## 4. Which finish: name, colour and material

Look at all three, never at the colour alone:

- **Name**: "Timing", "Bumper Fabric", "Grip Tape", "Blue Nitrile Tread" say what they are for. The `special` list in
  `finishes.json` is never picked by colour.
- **Material**: what the part is made of. A black plate is anodised or powder coated aluminium, a black printed block is
  plastic, a black roller is rubber or grip tape.
- **Colour**: the closest within that material.

The colours a CAD program hands out by itself (Onshape's pale blue, orange, green, ...) say nothing about the real part;
the script knows them and treats them as "no colour".

## 5. Reading a colour off a photo

`photo_colour.py` samples patches and names the closest finishes. Give it something white in the same light (`--white`: a
bumper number, a field tape, a banner); without it only light / dark and the hue can be trusted, and stage light spoils
even the hue. Look at the `--mark` picture: is every circle on the part you meant? `photo_match.py` renders the model
from where the photo was taken and sets both side by side; from 5 matching points it solves the camera.

## 6. Bumpers, numbers and lettering

- The fabric is its own finish on **slot 0 of every bumper mesh**, letters on slot 1. The game swaps one slot number, so
  `"fabric": "blue"` in the list, or that one slot in Unity, turns the robot blue.
- Bumpers are often called "Part 8": the script suggests parts of the right size; set `bumpers.match`.
- `bumpers.text` puts numbers and words on any side (`lettering.py`): letters follow curved fabric, `clear` first cuts away
  the raised letters the CAD has. Use the letter shapes the CAD itself models when there are any (`outlines()`); `font_from()` saves the
  letters of a finished bumper as a font file beside `colours.json`, so a rerun gives the same lettering. Otherwise `font` must be
  the file of the font the real robot uses: without it the step stops. Never a look-alike font, never letters traced from a picture;
  ask the team or the owner for the file.
- Adding numbers the CAD does not have adds triangles: offer it, don't just do it.

## 7. Showing it to the owner

Per part: `run.py shots` puts the CAD part beside the simplified one in its new colours, clear parts see-through, with the
finish names in the label. Copies of one part with another finish need a picture of their own.
`object_overview.py <shots> <objects folder>` then makes pages of 40 parts each, the quickest way to check every colour by eye;
`ONLY=<shot numbers> object_compose.py …` redoes single parts.

Send `colour_sheet.png` (four views, numbers, finish, source) and `colour_sources.png` (guesses in orange) with the list of
what the CAD lacks. "12 is red" is a complete answer: `colours.py answer` puts it first in the list, so it wins on every
later run.

## 8. A delivered file

`colour.py transfer` puts fresh colours on a delivered file part by part, so its lettering and the owner's edits stay.
Parts whose faces were edited are only recoloured when they are one colour. Write a new file, never over the delivered
one.

## 9. Unity

An FBX carries the base colour and the opacity, nothing else. `unity_remap.py` lists which finishes have a matching
material in the project and writes the block for the model's import settings; `--write` changes the project, so ask first. It only adds lines and keeps links that are already there; test it on a copy of the `.meta` first.

## 10. Mistakes behind these rules

- Clear finishes without a Principled BSDF look clear in Blender and **arrive solid in Unity**. The script rebuilds them;
  the check is the opacity in the exported FBX, not the Blender picture.
- A file saved by a newer Blender loses data when an older one saves it. The library may be newer than your Blender:
  read it, never save it ("File written by newer Blender binary" in the log). New finishes go into a file beside it.
- Rules by index or by area broke when a run changed the part order.
- Coloured the final file but not the exploded one: the per-part sheets showed the old colours.
- `colour.py check` takes the report to WRITE as its argument; given the colour list it once replaced it. It now refuses, but
  keep a copy of `colours.json` before any test.
- Two binders a search offered belonged to other teams: check the team and the year on the first page.
- Everything of one CAD colour was reported as "seen in a photo" although the photo showed one of the parts.
