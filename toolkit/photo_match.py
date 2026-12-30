# Photo and model side by side from the same place, so colours are compared part by part.
#   blender -b coloured.blend --python photo_match.py -- <photo> <points.json> <out.png>
#   blender -b coloured.blend --python photo_match.py -- probe <out.png> x,y ...
#       which part is at that pixel of the picture made before, its finish, and the exact point: paste it as "xyz" to
#       solve the camera. So: rough picture first, probe 6-8 spots that can be found in both, then the exact match.
# points.json: {"points": [{"px": [x, y], "at": "<object>"} | {"px": [x, y], "at": "<object>", "corner": "+x-y+z"} |
#                          {"px": [x, y], "xyz": [m, m, m]}, ...],
#               "from": [-1, -1, 0.5],            rough direction the photo was taken from (file axes); enough without points
#               "up": [0, 0, 1], "crop": [x, y, w, h], "tilt": 0, "size": 1.0}
# With 5 or more points (corners, wheel centres, well spread) the camera is solved: place, aim and zoom; the average miss
# in pixels is printed (good: under 1.5 % of the photo's width; a point far off is usually a wrong part). An object's
# point is the centre of its box, or the named corner / side ("+x", "-y+z", ...) of it in the file's axes.
# Output: photo | model | both blended, plus the camera in <out>.json for the next picture.
import json
import os
import re
import subprocess
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paths  # noqa: E402

A = sys.argv[sys.argv.index("--") + 1:]
if A[0] == "probe":
    with open(A[1] + ".json", encoding="utf-8") as f:
        J = json.load(f)
    R, C, (W, H) = np.array(J["R"]), Vector(J["C"]), J["size"]
    for o in bpy.data.objects:  # what the picture showed, nothing else
        o.hide_viewport = o.type != 'MESH' or any(c.name.startswith("REVIEW") for c in o.users_collection)
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    for a in A[2:]:
        x, y = [float(v) for v in a.split(",")]
        u, v = (x % J["panel"]) / J["scale"] + J["crop"][0], y / J["scale"] + J["crop"][1]
        d = Vector(R.T @ np.array((u - W / 2, H / 2 - v, -J["f_px"]))).normalized()
        at, seen = C.copy(), []
        for _ in range(3):  # the part in front and what is behind it (clear panels)
            ok, hit, n, i, o, m = bpy.context.scene.ray_cast(dg, at, d)
            if not ok:
                break
            e = o.evaluated_get(dg)
            mi = e.data.polygons[i].material_index
            seen.append(f"{o.name} [{o.material_slots[mi].material.name if mi < len(o.material_slots) and o.material_slots[mi].material else '-'}] {[round(q, 4) for q in hit]}")
            at = hit + d * 1e-3
        print(f"PHOTO {a} = photo pixel [{u:.0f}, {v:.0f}]:", "  behind it: ".join(seen) or "nothing", flush=True)
    sys.stdout.flush()
    os._exit(0)
photo, pf, out = A[:3]
with open(pf, encoding="utf-8") as f:
    J = json.load(f)
W, H = [int(v) for v in subprocess.run(["magick", "identify", "-format", "%w %h", photo + "[0]"], capture_output=True, text=True, check=True).stdout.split()]
vis = [o for o in bpy.data.objects if o.type == 'MESH' and not any(c.name.startswith("REVIEW") for c in o.users_collection)]
box = lambda o: np.array([o.matrix_world @ Vector(c) for c in o.bound_box])
P = np.concatenate([box(o) for o in vis])
lo, hi = P.min(0), P.max(0)
mid, size = (lo + hi) / 2, float(np.linalg.norm(hi - lo))
up = np.array(J.get("up", (0, 0, 1)), float)


def point(p):
    if "xyz" in p:
        return np.array(p["xyz"], float)
    o = bpy.data.objects.get(p["at"]) or next((q for q in vis if re.search(p["at"], q.name)), None)
    if o is None:
        raise SystemExit("PHOTO PROBLEM: no object " + p["at"])
    b = box(o)
    c = (b.min(0) + b.max(0)) / 2
    for s, ax in re.findall(r"([+-])([xyz])", p.get("corner", "")):
        k = "xyz".index(ax)
        c[k] = b[:, k].max() if s == "+" else b[:, k].min()
    return c


def look(d):
    """Camera rotation (rows = right, up, back) looking along -d with the horizon level."""
    z = d / np.linalg.norm(d)
    x = np.cross(up, z); x /= np.linalg.norm(x)
    return np.array([x, np.cross(z, x), z])


def rot(w):
    a = np.linalg.norm(w)
    if a < 1e-12:
        return np.eye(3)
    k = w / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def project(X, R, C, f):
    q = (X - C) @ R.T
    d = np.maximum(-q[:, 2], 1e-3)
    return np.stack([W / 2 + f * q[:, 0] / d, H / 2 - f * q[:, 1] / d], 1)


pts = J.get("points", [])
rough = np.array(J.get("from", (1, -1, .5)), float)
crop = J.get("crop", [0, 0, W, H])
miss = None
if len(pts) >= 5:
    X, U = np.array([point(p) for p in pts]), np.array([p["px"] for p in pts], float)
    best = None
    c0 = X.mean(0)
    spread = max(np.ptp(U[:, 0]), np.ptp(U[:, 1]))
    for f0 in (.9 * W, 1.6 * W, 3 * W):  # wide, normal and long lens; the rough direction, or all round when none is given
        for d in ([rough] if "from" in J else [np.array((np.cos(t), np.sin(t), h)) for t in np.arange(0, 6.28, .524) for h in (.15, .6)]):
            R = look(d)
            dist = f0 * float(np.ptp((X - c0) @ R[:2].T, axis=0).max()) / max(spread, 1)
            q = np.array([*np.zeros(3), 0, 0, 0, 0.0])
            unpack = lambda q: (rot(q[:3]) @ R, c0 + R.T @ (np.array((0, 0, dist)) * np.exp(q[5]) + np.array((q[3], q[4], 0)) * dist), f0 * np.exp(q[6]))
            res = lambda q: np.concatenate([((project(X, *unpack(q)) - U) / W).ravel(), .02 * q[5:7]])  # weak pull keeps the lens sane
            lam, e = 1e-2, res(q)
            for _ in range(80):
                Jc = np.stack([(res(q + 1e-5 * np.eye(7)[k]) - e) / 1e-5 for k in range(7)], 1)
                s = np.linalg.solve(Jc.T @ Jc + lam * np.diag(np.diag(Jc.T @ Jc) + 1e-9), -Jc.T @ e)
                n = res(q + s)
                if n @ n < e @ e:
                    small = np.abs(s).max() < 1e-7
                    q, e, lam = q + s, n, lam / 3
                    if small:
                        break
                else:
                    lam *= 4
                    if lam > 1e9:
                        break
            if best is None or e @ e < best[0]:
                best = (e @ e, *unpack(q))
    _, R, C, f = best
    off = np.linalg.norm(project(X, R, C, f) - U, axis=1)
    miss = float(off.mean())
    print(f"PHOTO camera solved from {len(pts)} points: average miss {miss:.0f} px ({100 * miss / W:.1f} % of the width)")
    for p, o in sorted(zip(pts, off), key=lambda z: -z[1])[:3]:
        print(f"PHOTO   {o:.0f} px off: {p.get('at', p.get('xyz'))} {p.get('corner', '')}")
else:
    R = look(rough)
    tl = np.radians(J.get("tilt", 0))
    R = np.array([[np.cos(tl), np.sin(tl), 0], [-np.sin(tl), np.cos(tl), 0], [0, 0, 1]]) @ R
    f = 1.6 * W
    q = (P - mid) @ R.T  # fill the cropped part of the photo
    need = max(np.ptp(q[:, 0]) / crop[2], np.ptp(q[:, 1]) / crop[3]) * f / J.get("size", 1.0)
    cx, cy = crop[0] + crop[2] / 2 - W / 2, H / 2 - crop[1] - crop[3] / 2
    C = mid + R.T @ np.array((-cx * need / f, -cy * need / f, need))
    print("PHOTO camera from the rough direction only (give 5 points for an exact match)")

sc = bpy.data.scenes.new("photo")
bpy.context.window.scene = sc
for o in vis:
    sc.collection.objects.link(o)
    o.hide_render = False
k = min(1.0, 1600 / max(W, H))
sc.render.engine = 'BLENDER_WORKBENCH'
sc.render.resolution_x, sc.render.resolution_y = round(W * k), round(H * k)
sc.render.image_settings.file_format = 'PNG'
sc.view_settings.view_transform = 'Standard'
sc.world = bpy.data.worlds.new("w")
sc.world.color = (.75, .75, .75)
sh = sc.display.shading
sh.light, sh.color_type, sh.show_cavity = 'STUDIO', 'MATERIAL', True
for m in bpy.data.materials:
    m.metallic, m.roughness = 0.0, max(m.roughness, .4)
cd = bpy.data.cameras.new("c")
cam = bpy.data.objects.new("c", cd)
sc.collection.objects.link(cam)
sc.camera = cam
cd.sensor_fit, cd.sensor_width, cd.lens = 'HORIZONTAL', 36, 36 * f / W
cd.clip_start, cd.clip_end = size / 200, size * 60
M = Matrix.Identity(4)
for i in range(3):
    for j in range(3):
        M[i][j] = R[j][i]
    M[i][3] = C[i]
cam.matrix_world = M
tmp = out + ".model.png"
sc.render.filepath = tmp
bpy.ops.render.render(write_still=True)
c = [round(v * k) for v in crop]
geo = f"{c[2]}x{c[3]}+{c[0]}+{c[1]}"
font = paths.font(bold=True)
lab_ = lambda t: ["-gravity", "NorthWest", "-font", font, "-pointsize", "30", "-undercolor", "white", "-annotate", "+8+8", t]
subprocess.run(["magick", "(", photo + "[0]", "-resize", f"{round(W * k)}x{round(H * k)}!", "-crop", geo, "+repage", "-write", "mpr:p", *lab_(" photo "), ")",
                "(", tmp, "-crop", geo, "+repage", "-write", "mpr:m", *lab_(" model "), ")",
                "(", "mpr:p", "mpr:m", "-compose", "blend", "-define", "compose:args=50,50", "-composite", *lab_(" both "), ")", "+append", out], check=True)
os.remove(tmp)
with open(out + ".json", "w", encoding="utf-8") as fh:
    json.dump({"R": R.tolist(), "C": C.tolist(), "f_px": f, "photo": photo, "size": [W, H], "miss_px": miss, "crop": crop, "scale": k, "panel": c[2]}, fh)
print("PHOTO wrote", out, flush=True)
sys.stdout.flush()
os._exit(0)
