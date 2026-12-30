# Links the finishes of a coloured robot to materials the Unity project already has, so the model gets real metal, rubber
# and clear plastic instead of the flat colours an FBX carries (Unity reads only the base colour and the opacity from it).
#   python3 unity_remap.py <colours.report.json> <Unity project> [--out block.txt]            shows the links, writes nothing in the project
#   python3 unity_remap.py <colours.report.json> <Unity project> --write "<model>.fbx.meta"   puts them in the model's import settings
# The table (finish -> Unity material name) is "unity" in finishes.json; a robot's own finishes and changes go in its
# colours.json as "unity": {"<finish>": "<material name>" | null}. null = keep the colour from the FBX.
# --write changes a Unity project: ask first. It keeps links that somebody made by hand, saves "<model>.fbx.meta.bak" beside
# the work (never inside Assets, where Unity would import it) and needs Unity to re-import the model.
import argparse
import json
import os
import re
import shutil
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser(description="unity_remap.py: see the header of this file")
ap.add_argument("report"); ap.add_argument("project"); ap.add_argument("--out"); ap.add_argument("--write"); ap.add_argument("--colours")
A = ap.parse_args()
with open(A.report, encoding="utf-8") as f:
    rep = json.load(f)
with open(os.path.join(HERE, "finishes.json"), encoding="utf-8") as f:
    table = {k: v for k, v in json.load(f)["unity"].items() if k != "about"}
cj = A.colours or os.path.join(os.path.dirname(os.path.abspath(A.report)), "..", "colours.json")
if os.path.exists(cj):
    with open(cj, encoding="utf-8") as f:
        table.update(json.load(f).get("unity", {}))
assets = os.path.join(A.project, "Assets")
if not os.path.isdir(assets):
    sys.exit(f"{assets} not found: give the Unity project's folder (the one that holds Assets)")
mats = {}
for d, _, fs in os.walk(assets):
    for x in fs:
        if x.endswith(".mat.meta"):
            with open(os.path.join(d, x), encoding="utf-8", errors="replace") as f:
                g = re.search(r"^guid: ([0-9a-f]{32})", f.read(), re.M)
            if g:
                mats.setdefault(x[:-9], []).append((os.path.relpath(os.path.join(d, x[:-5]), A.project).replace("\\", "/"), g[1]))
links, none, missing = [], [], []
for n in rep["finishes"]:
    u = table.get(n)
    if not u:
        none.append(n)
    elif u not in mats:
        missing.append((n, u))
    else:  # the shared materials folder before a robot's own copy
        links.append((n, u, *sorted(mats[u], key=lambda m: (not m[0].startswith("Assets/Materials/"), len(m[0]), m[0]))[0]))
entry = lambda n, g: (f"  - first:\n      type: UnityEngine:Material\n      assembly: UnityEngine.CoreModule\n      name: {json.dumps(n) if re.search(r'[:#]|^[^A-Za-z0-9]', n) else n}\n"
                      f"    second: {{fileID: 2100000, guid: {g}, type: 2}}\n")
for n, u, p, g in links:
    print(f"LINK  {n:36s} -> {u:24s} {p}")
for n in none:
    print(f"KEEP  {n:36s}    colour from the FBX (no close Unity material)")
for n, u in missing:
    print(f"GONE  {n:36s} -> {u}: not in this project, colour from the FBX")
block = "  externalObjects:\n" + "".join(entry(n, g) for n, _, _, g in links)
if A.out:
    with open(A.out, "w", encoding="utf-8", newline="\n") as f:
        f.write(block)
if A.write:
    with open(A.write, encoding="utf-8", newline="") as f:
        s = f.read()
    crlf = "\r\n" in s  # keep the file's own line ends: git would show every line as changed
    s = s.replace("\r\n", "\n")
    m = re.search(r"^  externalObjects:(?: \{\}\n|\n((?:  - first:\n(?:      .*\n)+    second: .*\n)*))", s, re.M)
    if not m or "ModelImporter:" not in s:
        sys.exit(f"{A.write} is not a model's import settings (.fbx.meta)")
    old = re.findall(r"  - first:\n(?:      .*\n)+    second: .*\n", m[1] or "")
    have = {re.search(r"name: (.*)", e)[1].strip().strip('"') for e in old}
    new = [entry(n, g) for n, _, _, g in links if n not in have]
    bak = os.path.join(os.path.dirname(os.path.abspath(A.report)), os.path.basename(A.write) + ".bak")
    shutil.copy2(A.write, bak)
    with open(A.write, "w", encoding="utf-8", newline="\r\n" if crlf else "\n") as f:
        f.write(s[:m.start()] + "  externalObjects:\n" + "".join(old + new) + s[m.end():] if old or new else s)
    print(f"written: {len(new)} links added, {len(old)} kept as they were; the file before is {bak}")
else:
    print(f"{len(links)} links, {len(none) + len(missing)} keep the FBX colour. Nothing written into the project.")
