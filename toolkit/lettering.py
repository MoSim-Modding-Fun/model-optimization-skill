# Raised lettering on bumpers (or any panel): any text, any font, on flat or curved faces. colour.py calls letter() for
# every entry of "bumpers": {"text": [...]} in the robot's colour list; a spec:
#   {"text": "1234", "side": "front" | "back" | "left" | "right" | "+x" | "-y" ...,      side in the file's own axes, or
#    "front": "-y", "up": "+z",                      which way the robot faces in this file (default front -y, up +z)
#    "height": 90, "width": 400,                     mm; one of them, or both = the text fits inside that box
#    "font": "<file.ttf | file.otf | outlines.json>",  default a bold sans of this machine; .json = {"A": [[[x, y], ...], ...], ...}
#    "bold": 0.0, "slant": 0.0, "spacing": 0.0,      stroke growth (share of the height), lean (0.2 = italic), extra gap
#    "shift": [0, 0], "raise": 1.6,                  mm along / up from the middle of the face; how far it stands out
#    "finish": "Bumper Fabric - White", "clear": true}      clear = first cut away raised letters the CAD has there
# Letters are flat caps that follow the surface with a thin side wall; about 20-60 triangles a letter.
# font_from() saves the letters a finished bumper already has as such a .json font, so a rerun gives the same lettering.
# outlines(objects, normal, up) reads the letter shapes of modelled letters for such a .json font.
import json
import math
import os

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import tessellate_polygon

AXES = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def frame(spec):
    """(outward normal, reading direction, up) of the wanted side."""
    up = Vector(AXES[spec.get("up", "+z")])
    f = Vector(AXES[spec.get("front", "-y")])
    right = f.cross(up)  # the robot's left-hand side seen from the front is f x up ...
    side = spec.get("side", "front")
    n = AXES.get(side)
    n = Vector(n) if n else {"front": f, "back": -f, "left": -right, "right": right}[side]
    return n, up.cross(n), up


def slim(L, tol):
    """Outline points within tol of the line through their neighbours dropped."""
    L = [Vector(p) for p in L]
    while len(L) > 4:
        best = min((abs((L[i] - L[i - 1]).cross((L[(i + 1) % len(L)] - L[i - 1]).normalized())), i) for i in range(len(L))
                   if (L[(i + 1) % len(L)] - L[i - 1]).length > 1e-9)
        if best[0] > tol:
            break
        L.pop(best[1])
    return L


def outlines(objects, normal, up):
    """{object name: loops} of the front faces of modelled letters, in metres (x = reading direction, y = up)."""
    n = Vector(normal).normalized(); up = (Vector(up) - n * n.dot(Vector(up))).normalized(); rt = up.cross(n)
    out = {}
    for o in objects:
        bm = bmesh.new(); bm.from_mesh(o.data); bm.transform(o.matrix_world); bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
        top = max(v.co.dot(n) for v in bm.verts)
        F = {f for f in bm.faces if f.normal.dot(n) > .995 and abs(f.calc_center_median().dot(n) - top) < 2e-4}
        out[o.name] = [[(v.co.dot(rt), v.co.dot(up)) for v in L] for L in rims(F)]
        bm.free()
    return out


def font_from(obj, finish, words, out):
    """Save the letter shapes a finished bumper already has as a .json font: words = {"+x": "NAME", "+y": "SPONSOR"}
    (side -> its text without spaces), finish = the letters' material. Use it as "font" in the colour list."""
    bm = bmesh.new(); bm.from_mesh(obj.data); bm.transform(obj.matrix_world); bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-5); bm.normal_update()
    mi = {i for i, m in enumerate(obj.data.materials) if m and m.name == finish}
    G = {}
    for side, text in words.items():
        n = Vector(AXES[side]); up = Vector((0, 0, 1)); rt = up.cross(n)
        fs = [f for f in bm.faces if f.material_index in mi and f.normal.dot(n) > .5]
        top = max(f.calc_center_median().dot(n) for f in fs)  # not the edges of the letters on the other sides
        left = dict.fromkeys(f for f in fs if f.calc_center_median().dot(n) > top - .03)
        isl = []
        while left:
            st, F = [next(iter(left))], set()
            while st:
                f = st.pop()
                if f in left:
                    left.pop(f); F.add(f); st += [g for e in f.edges for g in e.link_faces]
            isl.append([[(v.co.dot(rt), v.co.dot(up)) for v in L] for L in rims(F)])
        ends = lambda g: (min(p[0] for L in g for p in L), max(p[0] for L in g for p in L))
        isl.sort(key=lambda g: ends(g)[0])
        one = []
        for g in isl:  # pieces above each other (a T cut at the bend of the fabric, the dot of an i) are one letter
            if one and min(ends(g)[1], ends(one[-1])[1]) - ends(g)[0] > .5 * min(ends(g)[1] - ends(g)[0], ends(one[-1])[1] - ends(one[-1])[0]):
                one[-1] = one[-1] + g
            else:
                one.append(g)
        isl = one
        if len(isl) != len(text):
            wide = [tuple(round(1000 * f(p[i] for L in g for p in L)) for i in (0, 1) for f in (min, max)) for g in isl]
            raise SystemExit(f"LETTERING PROBLEM: side {side} has {len(isl)} letters, {text!r} has {len(text)}: left, right, bottom, top in mm {wide}")
        base = min(p[1] for g in isl for L in g for p in L); k = 1 / (max(p[1] for g in isl for L in g for p in L) - base)
        for ch, g in zip(text, isl):
            G.setdefault(ch, [[[round(p[0] * k, 5), round((p[1] - base) * k, 5)] for p in L] for L in g])
        gaps = [min(p[0] for L in b for p in L) - max(p[0] for L in a for p in L) for a, b in zip(isl, isl[1:])]
        G["_gap"] = round(sorted(gaps)[len(gaps) // 2] * k, 4)
    G["_cap"] = 1.0
    bm.free()
    with open(out, "w", encoding="utf-8") as f:
        json.dump(G, f)
    return sorted(G)


def rims(faces):
    """Closed loops of vertices around a set of faces."""
    faces = dict.fromkeys(sorted(faces, key=lambda f: [round(c, 7) for c in f.calc_center_median()]))  # the same order on every run
    E = [e for e in dict.fromkeys(e for f in faces for e in f.edges) if sum(f in faces for f in e.link_faces) == 1]
    adj, left, out = {}, dict.fromkeys(E), []
    for e in E:
        for v in e.verts:
            adj.setdefault(v, []).append(e)
    while left:
        e = next(iter(left)); left.pop(e); s, c = e.verts; L = [s]
        while c is not s:
            L.append(c)
            e = next((q for q in adj[c] if q in left), None)
            if e is None:
                break
            left.pop(e); c = e.other_vert(c)
        out.append(L)
    return out


def bold_font():
    """A bold sans font file of this machine (event rules want thick strokes), or None = Blender's own thin one."""
    for f in ("C:/Windows/Fonts/arialbd.ttf", "/System/Library/Fonts/Supplemental/Arial Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
              "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf", "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf",
              "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf"):
        if os.path.exists(f):
            return f


def glyphs(spec):
    """[letters] of the text, each a list of loops, laid out along x, unscaled."""
    text, font = spec["text"], spec.get("font") or bold_font()
    if font and font.lower().endswith(".json"):
        with open(font, encoding="utf-8") as f:
            G = json.load(f)
        out, x = [], 0.0
        cap = G.get("_cap") or max(p[1] for L in G[text.replace(" ", "")[0]] for p in L) - min(p[1] for L in G[text.replace(" ", "")[0]] for p in L)
        gap = G.get("_gap", 0.17) + spec.get("spacing", 0.0)
        for ch in text:
            if ch == " ":
                x += 0.45 * cap
                continue
            g = G[ch]
            lo, hi = min(p[0] for L in g for p in L), max(p[0] for L in g for p in L)
            out.append([[(p[0] - lo + x, p[1]) for p in L] for L in g])
            x += hi - lo + gap * cap
        return out
    cu = bpy.data.curves.new("lettering", 'FONT')
    if font:
        cu.font = bpy.data.fonts.load(font)
    cu.body, cu.resolution_u, cu.offset = text, spec.get("curve_steps", 3), spec.get("bold", 0.0)
    cu.space_character = 1.0 + spec.get("spacing", 0.0)
    cu.fill_mode = 'FRONT' if cu.dimensions == '3D' else 'BOTH'
    ob = bpy.data.objects.new("lettering", cu); bpy.context.scene.collection.objects.link(ob)
    bpy.context.view_layer.update()
    me = bpy.data.meshes.new_from_object(ob.evaluated_get(bpy.context.evaluated_depsgraph_get()))
    bm = bmesh.new(); bm.from_mesh(me); bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
    out, seen = [], set()
    for f in bm.faces:  # one island of faces = one letter (or the dot of an i)
        if f in seen:
            continue
        isl, st = set(), [f]
        while st:
            q = st.pop()
            if q in isl:
                continue
            isl.add(q); st += [g for e in q.edges for g in e.link_faces if g not in isl]
        seen |= isl
        out.append([[(v.co.x, v.co.y) for v in L] for L in rims(isl)])
    bm.free(); bpy.data.objects.remove(ob); bpy.data.curves.remove(cu); bpy.data.meshes.remove(me)
    return out


def clear(bm, n, rt, up, log):
    """Cut the raised letters off one face of a bumper that is extruded along rt: the stretch that stands out is removed
    and closed with the plain profile beside it. Returns True if it found some."""
    top = max(v.co.dot(n) for v in bm.verts)
    tree = BVHTree.FromBMesh(bm)
    T = [v.co.dot(rt) for v in bm.verts]; U = [v.co.dot(up) for v in bm.verts]
    ts = np.linspace(min(T), max(T), 700); us = np.linspace(min(U), max(U), 60)
    D = np.full((len(us), len(ts)), np.nan)
    for a, u in enumerate(us):
        for b, t in enumerate(ts):
            hit = tree.ray_cast(rt * float(t) + up * float(u) + n * (top + .01), -n, .03)[0]
            if hit:
                D[a, b] = hit.dot(n)
    rows = [a for a in range(len(us)) if np.isfinite(D[a]).sum() > .3 * len(ts)]
    if not rows:
        return False
    plain = {a: float(np.nanmedian(D[a])) for a in rows}  # letters cover less than half of a row
    face = max(plain.values())
    col = {b for a in rows if plain[a] > face - 6e-3 for b in range(len(ts)) if 3e-4 < D[a, b] - plain[a] < 6e-3}
    if not col or top - face < 3e-4:
        return False
    step = float(ts[1] - ts[0])
    raised = [v.co.dot(rt) for v in bm.verts if v.co.dot(n) > face + 2e-4 and ts[min(col)] - 2 * step < v.co.dot(rt) < ts[max(col)] + 2 * step]
    if not raised:
        return False
    lo, hi = min(raised) - 2e-3, max(raised) + 2e-3
    for c in (lo, hi):
        F = [f for f in bm.faces if any(v.co.dot(n) > top - .1 for v in f.verts)]
        E = {e for f in F for e in f.edges}; V = {v for f in F for v in f.verts}
        bmesh.ops.bisect_plane(bm, geom=list(V) + list(E) + F, plane_co=rt * c, plane_no=rt, dist=1e-6)
    for deep in (6, 8, 10, 13, 16, 20):  # mm below the plain face: the first depth whose edge is just the two profiles
        kill = [f for f in bm.faces if all(v.co.dot(n) > face - deep / 1000 and lo - 1e-5 < v.co.dot(rt) < hi + 1e-5 for v in f.verts)]
        ks = set(kill)
        rim = {v for f in kill for e in f.edges if sum(g in ks for g in e.link_faces) == 1 for v in e.verts}
        A = sorted((v for v in rim if abs(v.co.dot(rt) - lo) < 2e-5), key=lambda v: v.co.dot(up))
        B = sorted((v for v in rim if abs(v.co.dot(rt) - hi) < 2e-5), key=lambda v: v.co.dot(up))
        if len(A) + len(B) == len(rim) and len(A) > 1 and len(B) > 1:
            break
    else:
        log("PROBLEM: the old letters could not be cut off cleanly: left in place")
        return False
    bmesh.ops.delete(bm, geom=kill, context='FACES')
    i = j = 0
    while i < len(A) - 1 or j < len(B) - 1:
        q = j == len(B) - 1 or (i < len(A) - 1 and A[i + 1].co.dot(up) <= B[j + 1].co.dot(up))
        f = bm.faces.new((A[i], B[j], A[i + 1]) if q else (A[i], B[j], B[j + 1]))
        f.normal_update()
        if f.normal.dot(n) < 0:
            f.normal_flip()
        i, j = (i + 1, j) if q else (i, j + 1)
    log(f"old letters cut off: {len(kill)} faces")
    return True


def letter(objects, spec, get_finish, log=lambda *a: print("LETTERING", *a, flush=True)):
    """Put spec's text on the outermost of objects on that side. Changes the mesh (made single-user) of that object."""
    n, rt, up = frame(spec)
    objects = [o for o in objects if o.type == 'MESH' and len(o.data.polygons)]
    if not objects:
        raise SystemExit("LETTERING PROBLEM: no bumper to put " + repr(spec["text"]) + " on")
    reach = lambda o: max((o.matrix_world @ Vector(c)).dot(n) for c in o.bound_box)
    span = lambda o: np.ptp([(o.matrix_world @ Vector(c)).dot(rt) for c in o.bound_box])
    if spec.get("object"):
        o = bpy.data.objects[spec["object"]]
    else:  # the widest bumper part on that side
        far = max(map(reach, objects))
        o = max((q for q in objects if reach(q) > far - .03), key=span)
    if o.data.users > 1:
        o.data = o.data.copy()
    me, X = o.data, o.matrix_world.copy()
    if not len(me.materials):
        me.materials.append(None)
    bm = bmesh.new(); bm.from_mesh(me); bm.transform(X); bm.normal_update()
    if spec.get("clear"):
        clear(bm, n, rt, up, log)
        bm.normal_update()
    tree = BVHTree.FromBMesh(bm)
    far = max(v.co.dot(n) for v in bm.verts) + .05
    P = np.array([(v.co.dot(rt), v.co.dot(up)) for v in bm.verts if v.co.dot(n) > far - .05 - .035])

    def depth(x, z):
        h = tree.ray_cast(rt * x + up * z + n * far, -n, .2)
        return None if h[0] is None else h[0].dot(n)

    x0, z0 = (P[:, 0].min() + P[:, 0].max()) / 2, (P[:, 1].min() + P[:, 1].max()) / 2
    zs = np.linspace(P[:, 1].min(), P[:, 1].max(), 81)
    pr = [(z, depth(x0, z)) for z in zs]
    pr = [(z, d) for z, d in pr if d is not None]
    flat = [z for z, d in pr if d > max(d for _, d in pr) - 3e-4]  # the middle of the flat band, not of the whole part
    z0 = (flat[0] + flat[-1]) / 2
    sh = spec.get("shift", (0, 0)); x0 += sh[0] / 1000; z0 += sh[1] / 1000
    G = glyphs(spec)
    A = np.array([p for g in G for L in g for p in L])
    a, b, c, d = A[:, 0].min(), A[:, 0].max(), A[:, 1].min(), A[:, 1].max()
    sl = spec.get("slant", 0.0)
    wide = (b - a) + sl * (d - c)
    ks = [q for q in (spec.get("height") and spec["height"] / 1000 / (d - c), spec.get("width") and spec["width"] / 1000 / wide) if q]
    k = min(ks) if ks else .6 * (pr[-1][0] - pr[0][0]) / (d - c)
    G = [[slim([((p[0] + sl * (p[1] - c) - a - wide / 2) * k, (p[1] - (c + d) / 2) * k) for p in L], spec.get("tol", .25) / 1000) for L in g] for g in G]
    # cuts where the face bends, so the caps follow it
    prof = [(z, q) for z, q in pr if abs(z - z0) < (d - c) * k / 2 + .01]
    cuts, i = [], 0
    while i < len(prof) - 1:
        j = i + 1
        while j + 1 < len(prof) and all(abs(prof[i][1] + (prof[j + 1][1] - prof[i][1]) * (z - prof[i][0]) / (prof[j + 1][0] - prof[i][0]) - q) < 4e-4
                                        for z, q in prof[i + 1:j + 1]):
            j += 1
        cuts.append(prof[j][0] - z0); i = j
    fin = get_finish(spec["finish"])
    if fin.name not in [m.name if m else None for m in me.materials]:
        me.materials.append(fin)
    mi = [m.name if m else None for m in me.materials].index(fin.name)
    up_by, sunk, faces, miss = spec.get("raise", 1.6) / 1000, 8e-4, 0, 0
    for g in G:
        lb = bmesh.new()
        vv = [lb.verts.new((p.x, p.y, 0)) for L in g for p in L]
        for t in tessellate_polygon([[Vector((p.x, p.y, 0)) for p in L] for L in g]):
            f = lb.faces.new([vv[i] for i in t]); f.normal_update()
            if f.normal.z < 0:
                f.normal_flip()
        bmesh.ops.dissolve_limit(lb, angle_limit=.01, verts=[], edges=[e for e in lb.edges if not e.is_boundary])
        for z in cuts:
            bmesh.ops.bisect_plane(lb, geom=lb.verts[:] + lb.edges[:] + lb.faces[:], plane_co=(0, z, 0), plane_no=(0, 1, 0), dist=1e-5)
        bmesh.ops.triangulate(lb, faces=[f for f in lb.faces if len(f.verts) > 4])
        for _ in range(4):  # where the face also bends sideways (a rounded corner, a bulge): split what would sink in
            bent = []
            for e in lb.edges:
                a_, b_ = (v.co for v in e.verts); m = (a_ + b_) / 2
                q = [depth(x0 + c_.x, z0 + c_.y) for c_ in (a_, b_, m)]
                if None not in q and e.calc_length() > 4e-3 and abs(q[2] - (q[0] + q[1]) / 2) > .35 * up_by:
                    bent.append(e)
            if not bent:
                break
            bmesh.ops.subdivide_edges(lb, edges=bent, cuts=1)
            bmesh.ops.triangulate(lb, faces=[f for f in lb.faces if len(f.verts) > 3])
        cap, wall = {}, {}
        for v in lb.verts:
            q = depth(x0 + v.co.x, z0 + v.co.y)
            if q is None:
                miss += 1; q = max(p[1] for p in pr)
            p = rt * (x0 + v.co.x) + up * (z0 + v.co.y)
            cap[v] = bm.verts.new(p + n * (q + up_by))
            if v.is_boundary:
                wall[v] = bm.verts.new(p + n * (q - sunk))
        for f in lb.faces:
            q = bm.faces.new([cap[v] for v in f.verts]); q.material_index = mi; q.smooth = True; faces += 1
        for e in lb.edges:
            if e.is_boundary:
                s, c_ = e.link_loops[0].vert, e.link_loops[0].link_loop_next.vert
                q = bm.faces.new((cap[c_], cap[s], wall[s], wall[c_])); q.material_index = mi; faces += 1
                for w in q.edges:
                    w.smooth = False
        lb.free()
    bm.normal_update(); bm.transform(X.inverted()); bm.to_mesh(me); bm.free(); me.update()
    if miss:
        log(f"PROBLEM: {miss} letter points hang over the edge of {o.name}; make {spec['text']!r} smaller or shift it")
    log(f"{spec['text']!r} on {o.name}, side {spec.get('side', 'front')}: {wide * k * 1000:.0f} x {(d - c) * k * 1000:.0f} mm, {faces} faces, {len(cuts)} bends")
    return o
