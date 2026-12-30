# Numbered colour sheet the owner can answer ("12 is red"), and a picture of what is only guessed.
#   blender -b coloured.blend --python coloursheet.py -- <colours.report.json> <out dir> [max numbers, default 60]
# Writes colour_sheet.png (4 views with numbers + legend: number, finish, where the colour comes from, parts) and
# colour_sources.png (green = seen in a photo or said by the owner, blue = from the CAD, name, part type or an earlier file, orange = guess).
# Numbers are the report's group numbers, so colours.py answer finds the parts.
import json
import math
import os
import subprocess
import sys

import bpy
import numpy as np
from mathutils import Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paths  # noqa: E402

A = sys.argv[sys.argv.index("--") + 1:]
REP, OUT, MAXN = A[0], A[1], int(A[2]) if len(A) > 2 else 60
os.makedirs(OUT, exist_ok=True)
with open(REP, encoding="utf-8") as f:
    R = json.load(f)
of, big = {}, {}
for g in R["groups"]:  # an object with several finishes gets the number of its biggest group
    for n in g["objects"]:
        if n not in of or g["area"] > big[n]:
            of[n], big[n] = g["n"], g["area"]
G = {g["n"]: g for g in R["groups"]}
W, H = 1500, 1125
sc = bpy.data.scenes.new("sheet")
bpy.context.window.scene = sc
obs = [bpy.data.objects[n] for n in of if n in bpy.data.objects]
for o in obs:
    sc.collection.objects.link(o)
    o.hide_render = False
sc.render.engine = 'BLENDER_WORKBENCH'
sc.render.resolution_x, sc.render.resolution_y = W, H
sc.render.image_settings.file_format = 'PNG'
sc.render.film_transparent = False
sc.view_settings.view_transform = 'Standard'
sc.render.dither_intensity = 0
sc.world = bpy.data.worlds.new("w")
sc.world.color = (1, 1, 1)
sh = sc.display.shading
P = np.array([o.matrix_world @ Vector(c) for o in obs for c in o.bound_box])
lo, hi = P.min(0), P.max(0)
mid, rad = Vector((lo + hi) / 2), float(np.linalg.norm(hi - lo)) / 2
cam = bpy.data.objects.new("c", bpy.data.cameras.new("c"))
cam.data.lens, cam.data.clip_start, cam.data.clip_end = 60, rad / 50, rad * 50
sc.collection.objects.link(cam)
sc.camera = cam
VIEWS = [(1, -1, .7), (-1, 1, .7), (-1, -1, -.5), (1, 1, -.5)]
lin = lambda x: x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4


def shoot(v, path):
    d = Vector(v).normalized()
    cam.rotation_euler = (-d).to_track_quat('-Z', 'Y').to_euler()
    bpy.context.view_layer.update()
    # fit: back off until every corner is inside the frame
    Q = np.array(cam.matrix_world.to_3x3()).T @ (P - np.array(mid)).T
    t = 18 / cam.data.lens
    dist = max((np.abs(Q[0]) / t + Q[2]).max(), (np.abs(Q[1]) / (t * H / W) + Q[2]).max()) * 1.03
    cam.location = mid + d * float(dist)
    sc.render.filepath = path
    bpy.ops.render.render(write_still=True)


def pixels(path):
    im = bpy.data.images.load(path, check_existing=False)
    im.colorspace_settings.name = 'Non-Color'
    a = np.empty(W * H * 4, np.float32)
    im.pixels.foreach_get(a)
    bpy.data.images.remove(im)
    return np.rint(a.reshape(H, W, 4)[::-1, :, :3] * 255).astype(np.int32)


def colour_by(f):
    for o in obs:
        o.color = (*[lin(x) for x in f(of[o.name])], 1)


tmp = lambda n: os.path.join(OUT, n)
for m in bpy.data.materials:  # Workbench draws metals nearly black: show the plain colour
    m.metallic, m.roughness = 0.0, max(m.roughness, 0.4)
sh.light, sh.color_type, sh.show_cavity = 'STUDIO', 'MATERIAL', True
sc.display.render_aa = '8'
for i, v in enumerate(VIEWS):
    shoot(v, tmp(f"_c{i}.png"))
sh.light, sh.color_type, sh.show_cavity = 'FLAT', 'OBJECT', False
sc.display.render_aa = 'OFF'
colour_by(lambda n: ((n & 15) * 16 / 255 + 8 / 255, (n >> 4 & 15) * 16 / 255 + 8 / 255, (n >> 8 & 15) * 16 / 255 + 8 / 255))
sc.world.color = (0, 0, 0)
spot = {}
for i, v in enumerate(VIEWS):
    shoot(v, tmp("_id.png"))
    a = pixels(tmp("_id.png"))
    bg = a.max(2) < 4
    ids = (a[..., 0] >> 4) + (a[..., 1] >> 4) * 16 + (a[..., 2] >> 4) * 256
    ids[bg] = 0
    s = ids[::3, ::3]
    n, c = np.unique(s, return_counts=True)
    for k, cnt in zip(n.tolist(), c.tolist()):
        if k not in G or cnt < 12:
            continue
        m = s == k
        depth, last = 0, m
        while m.any():  # the innermost point of the part's biggest visible patch
            last, depth = m, depth + 1
            q = m.copy()
            q[1:] &= m[:-1]; q[:-1] &= m[1:]; q[:, 1:] &= m[:, :-1]; q[:, :-1] &= m[:, 1:]
            q[0] = q[-1] = False; q[:, 0] = q[:, -1] = False
            m = q
        y, x = np.argwhere(last)[0]
        if k not in spot or depth > spot[k][0]:
            spot[k] = (depth, i, int(x) * 3, int(y) * 3, cnt)
show = sorted(sorted(spot, key=lambda k: -G[k]["area"])[:MAXN])
SRC = {"photo": (.25, .62, .32), "owner": (.25, .62, .32), "guess": (.95, .50, .10)}
colour_by(lambda n: SRC.get(G[n]["from"], (.45, .58, .78)))
sh.light, sh.show_cavity = 'STUDIO', True
sc.world.color = (1, 1, 1)
sc.display.render_aa = '8'
for i in (0, 1):
    shoot(VIEWS[i], tmp(f"_g{i}.png"))

font = paths.font(bold=True)
q = lambda s: s.replace("\\", "").replace("'", "`")
placed = {}
for i in range(4):
    L, done = [], []
    for k in [k for k in show if spot[k][1] == i]:
        x, y = spot[k][2:4]
        for _ in range(40):  # push labels off each other
            c = next((p for p in done if abs(p[0] - x) < 46 and abs(p[1] - y) < 34), None)
            if c is None:
                break
            y = c[1] + 34 if y >= c[1] else c[1] - 34
        y = min(max(y, 20), H - 20)
        done.append((x, y))
        if abs(x - spot[k][2]) + abs(y - spot[k][3]) > 20:
            L.append(f"stroke #222 stroke-width 2 line {x},{y} {spot[k][2]},{spot[k][3]}")
        g = G[k]
        ring = {"photo": "#2f8f43", "owner": "#2f8f43", "guess": "#f07f13"}.get(g["from"], "#4a6fa5")
        L.append(f"fill white stroke {ring} stroke-width 3 roundrectangle {x - 21},{y - 15} {x + 21},{y + 15} 8,8")
        L.append(f"fill black stroke none font-size 24 text {x - 7 * len(str(k))},{y + 9} '{k}'")
    with open(tmp(f"_l{i}.mvg"), "w", encoding="utf-8") as f:
        f.write("\n".join(L) or "point 0,0")
rows = -(-len(show) // 2)
LW, LH = 2 * W, 34 * rows + 80
L = ["fill black font-size 26 text 20,40 'Number, finish, where the colour comes from, parts. Answer with numbers, for example: 12 is red'"]
srgb = lambda x: 12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055
for j, k in enumerate(show):
    g = G[k]
    x, y = 20 + (j // rows) * W, 66 + 34 * (j % rows)
    v = R["finishes"].get(g["finish"], {}).get("rgb") or (.5, .5, .5)
    c = "#" + "".join(f"{int(255 * min(max(srgb(t), 0), 1)):02x}" for t in v)
    L.append(f"fill {c} stroke #555 stroke-width 1 rectangle {x + 52},{y} {x + 92},{y + 26}")
    src = "CAD colour, photo" if g["from"] == "cad" and "photo" in g["why"] else {"cad": "CAD colour", "type": "part type", "delivered": "as delivered"}.get(g["from"], g["from"])
    t = f"{g['finish']}  ({src})  {g['part'][:52]}" + (f"  x{len(g['objects'])}" if len(g["objects"]) > 1 else "")
    L.append(f"fill black stroke none font-size 22 text {x},{y + 21} '{k}' text {x + 104},{y + 21} '{q(t)}'")
with open(tmp("_leg.mvg"), "w", encoding="utf-8") as f:
    f.write("\n".join(L))
run = lambda *a: subprocess.run(["magick", *a], check=True, cwd=OUT)
for i in range(4):
    run(f"_c{i}.png", "-font", font, "-draw", f"@_l{i}.mvg", "-trim", "+repage", "-gravity", "center", "-background", "white", "-extent",
        f"{W}x%[fx:h+30]", f"_v{i}.png")
run("-size", f"{LW}x{LH}", "xc:white", "-font", font, "-draw", "@_leg.mvg", "_leg.png")
run("(", "_v0.png", "_v1.png", "+append", ")", "(", "_v2.png", "_v3.png", "+append", ")", "_leg.png", "-append", "+repage", "colour_sheet.png")
n = {k: round(sum(g["area"] for g in R["groups"] if SRC.get(g["from"]) == c), 1) for k, c in (("photo or owner", SRC["photo"]), ("guess", SRC["guess"]))}
cap = f"green: seen in a photo or said by the owner ({n['photo or owner']} %)    blue: from the CAD, name, part type or delivered file ({100 - n['photo or owner'] - n['guess']:.1f} %)    orange: guessed ({n['guess']} %)"
run("(", "_g0.png", "_g1.png", "+append", ")", "(", "-size", f"{LW}x60", "xc:white", "-font", font, "-pointsize", "28", "-fill", "black", "-annotate", "+20+40", cap.replace("%", "%%"), ")", "-append", "+repage", "colour_sources.png")
for f in os.listdir(OUT):
    if f.startswith("_"):
        os.remove(tmp(f))
print("COLOURSHEET", len(show), "numbers of", len(G), "groups;", cap, flush=True)
sys.stdout.flush()
os._exit(0)
