# Colour step: gives every visible part a named finish from the asset library. One script for every robot; what is special
# about a robot is in its colour list (_work/colours.json). Shapes never change (checked at the end).
#   blender -b in.blend --python colour.py -- draft <colours.json>                      a first colour list to fill in
#   blender -b in.blend --python colour.py -- apply <colours.json> <out.blend> <report.json>
#   blender -b in.blend --python colour.py -- learn <colours.json> <coloured.blend>     the list that gives in.blend the
#                       colours of a file somebody coloured by hand (objects matched by name): keeps an owner's recolours
#   blender -b delivered.blend --python colour.py -- transfer <coloured.blend> <its report.json> <out.blend> <report.json> [keep regex]
#                       the colours of a fresh coloured file put on a delivered one, part by part, so its lettering and the
#                       owner's edits stay; parts whose faces were edited get the colour only when it is one colour; objects
#                       that match the keep regex are left alone
#   blender -b in.blend --python colour.py -- check <report.json>                       check a finished file, save nothing
# run.py calls "apply" on every run, before any picture is taken.
#
# colours.json (all keys optional):
#   "parts":  [{"name": "<regex on the part name>", "finish": "<finish>",
#               "from": "photo" (this part is in the photo) | "owner" (they said so) | "delivered" (as in an earlier file) | "cad" | "guess",
#               "photo": "<file>", "was": "<regex on the slot's current material>", "cad": "0.80 0.54 0.00",
#               "under": "<regex on any parent's name>", "size": [mm, mm, mm], "objects": ["<exact name>", ...]}, ...]
#               First match wins. Part names, never list positions or areas: those change from run to run. Generic names
#               ("Part 1") need cad, under, size or objects as well. A rule changes CAD colours; to change a library
#               part's own finish it needs "was" ("." = whatever it was).
#   "cad":    {"0.274 0.012 0.318": {"finish": ..., "from": ...}}    a CAD colour the team used on purpose;
#               "from": "photo" = checked on a photo of some part with it: those parts still count as "from the CAD"
#   "finishes": {"<name>": {"rgb": [linear], "metal": 0, "rough": 0.5, "alpha": 1}}    only what no library finish covers
#   "bumpers": {"match": "<regex>", "fabric": "red" | "blue" | "white" | "<finish>", "letters": "<finish>",
#               "text": [<lettering.py specs>]}      fabric is always slot 0 and letters slot 1: one swap changes the colour
#   "frame": {"front": "-y", "up": "+z"},                    which way the robot faces, for the text
#   "max_finishes": 24, "lacks_ok": ["net", ...],
#   "alias": {"<name in the coloured file>": "<finish>"}      for learn only
#
# Who decides, first match wins: parts rule > belt / pulley > the library part's own finish > part type (types below) >
# finish written in the name ("Black Oxide") > cad table > nearest library finish by name, colour and material.
import collections
import hashlib
import json
import math
import os
import re
import sys

import bpy
import mathutils
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paths  # noqa: E402

args = sys.argv[sys.argv.index("--") + 1:]
MODE = args[0]
CFG = args[1] if MODE in ("apply", "draft", "learn") else None
OUT = args[2] if MODE == "apply" else args[3] if MODE == "transfer" else None
REP = args[3] if MODE == "apply" else args[4] if MODE == "transfer" else args[1] if MODE == "check" else None
if REP and os.path.exists(REP):  # a report must never replace a colour list
    with open(REP, encoding="utf-8") as f_:
        if '"groups"' not in f_.read():
            print(f"COLOUR PROBLEM: {REP} exists and is not a colour report; give another name for the report"); sys.stdout.flush(); os._exit(3)
with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "finishes.json"), encoding="utf-8") as f:
    FIN = json.load(f)
cfg = {}
if CFG and os.path.exists(CFG):
    with open(CFG, encoding="utf-8") as f:
        cfg = json.load(f)
CAD = re.compile(r"^\d(\.\d+)?_\d(\.\d+)?_\d(\.\d+)?")
# Colours Onshape hands out by itself (seen on unrelated robots): they say nothing about the real part
PALETTE = [(0.616, 0.812, 0.929), (0.769, 0.886, 0.953), (0.973, 0.529, 0.004), (0.980, 0.714, 0.004), (0.231, 0.380, 0.706),
           (0.349, 0.686, 0.192)]
AL, ALM = "Aluminum - Plain", "Aluminum - Machined"
NOT = r"(?!.*(plate|mount|guard|cover|spacer|bracket|housing|block|shim|tension|holder|hub\b|shaft|standoff|retainer|clamp|washer|screw|bolt|cap\b))"
# (type, part-name regex, finish). A finish of None = by the CAD colour, plastic.
# The belt rule is anchored: in "shaft ... 15mm belt" the part is the shaft. "Hub pulley" and "plate sprocket" are what the last word says.
STRONG = [("belt", "^" + NOT + r".*(\bbelts?\b|htd.*belt|\d+[- ]?t[- ]*[- ]?5m\b|\d{3}-5m-)", "Timing - HTD Belt"),
          ("pulley", NOT + r".*(pulle?y|\d+ ?t (gt2|htd)|htd \d+ ?(t|tooth)|\bgt2 \d)", "Timing - Pulley")]
TYPES = [("chain", NOT + r".*\bchain\b", "Steel - Plain"),
         ("bushing", r"bushing", "Bronze - Bushing"),
         ("bearing", NOT + r".*(bearing|sprag|kaydon)", ALM),
         ("nut, screw or rivet", r"screw|shcs|bhcs|fhcs|\bbolt\b|\bnut\b|locknut|rivet|\b9\d{4}a\d+", "Steel - Black Oxide"),
         ("washer or shim", r"washer|\bshim", "Steel - Plain"),
         ("retaining ring", r"retaining ring|circlip|snap ring|e-clip", "Steel - Plain"),
         ("sprocket", NOT + r".*sprocket", "Steel - Gear"),
         ("steel gear", r"steel.*(gear|pinion)|(gear|pinion).*steel|pinion|bevel gear|\d+t 20dp steel", "Steel - Gear"),
         ("gear", NOT + r".*(\bgears?\b|\bspur\b|\brack\b.*dp)", "Aluminum - Gear"),
         ("spring", r"\bsprings?\b", "Steel - Plain"),
         ("blue tread", r"nitrile", "Blue Nitrile Tread"),
         ("clear panel", r"polycarb|lexan|acrylic|\bclear\b", "Polycarbonate - Transparent"),
         ("wood", r"plywood|\bwood\b", "Wood - Plywood"),
         ("battery", r"\bbattery\b(?!.*(tray|mount|strap|holder|box|plate))", "Plastic - Light Grey"),
         ("net", r"\bnet(ting)?\b", "Plastic - Black"),
         ("cable", r"\b(cable|wire|hose)s?\b", "Plastic - Black"),
         ("electronics", r"spark ?(max|flex)|\btalon|\bvictor\b|roborio|power distribution|\bpdh\b|\bpdp\b|cancoder", "Plastic - Black"),
         ("printed or plastic part", r"3d ?p|print|\bpla\b|petg|onyx|nylon|delrin|acetal|hdpe|uhmw|abs\b", None),
         ("wheel or roller tread", r"flex wheel|squish|compliant|stealth|urethane|colson|tread|omni|grip", "rubber"),
         ("standoff, shaft or tube stock", r"standoff|churro|hex shaft|rounded hex|hex \(|\bshaft\b|axle|box tube|round tube|\bangle\b|gusset|versa", "stock")]
WRITTEN = [("Steel - Black Oxide", r"black.?oxide|alloy steel"), ("Brass", r"\bbrass\b"), ("Bronze - Bushing", r"\bbronze\b"),
           ("Steel - Machined", r"stainless|18-8|zinc|chrome"), ("Anodized Aluminum - Black", r"black.?anodi[sz]ed|carbon fib"),
           ("Polycarbonate - Transparent", r"polycarb|lexan|acrylic")]
WORDS = {"steel": "Steel", "aluminum": "Aluminum", "aluminium": "Aluminum", "rubber": "Rubber", "hdpe": "HDPE", "delrin": "Plastic",
         "plastic": "Plastic", "nylon": "Plastic", "onyx": "Plastic"}
RANK = {"owner": 0, "photo": 1, "library part": 2, "delivered": 3, "name": 4, "type": 5, "cad": 6, "guess": 7}


def log(*a):
    print("COLOUR", *a, flush=True)


def visible(o):
    return not any(c.name.startswith("REVIEW") for c in o.users_collection)


def part(n):
    return re.sub(r"((__|~)\d+|\.\d{3})+$", "", n.split(" [")[0]).strip()


def words(n):
    """Part name as matched by the type table: lower case, underscores as spaces."""
    return re.sub(r"[_]+", " ", part(n)).lower()


def srgb(c):
    return tuple(12.92 * x if x <= 0.0031308 else 1.055 * x ** (1 / 2.4) - 0.055 for x in c)


def lab(rgb):
    M = ((0.4124, 0.3576, 0.1805), (0.2126, 0.7152, 0.0722), (0.0193, 0.1192, 0.9505))
    v = [sum(a * b for a, b in zip(r, rgb)) / w for r, w in zip(M, (0.9505, 1.0, 1.089))]
    q = [x ** (1 / 3) if x > 0.008856 else 7.787 * x + 16 / 116 for x in v]
    return np.array((116 * q[1] - 16, 500 * (q[0] - q[1]), 200 * (q[1] - q[2])))


def bsdf(m):
    if not m or not m.node_tree:
        return None
    return next((n for n in m.node_tree.nodes if n.bl_idname == 'ShaderNodeBsdfPrincipled'), None)


def values(m):
    """What the FBX export takes from a material; None when it has no Principled BSDF."""
    p = bsdf(m)
    if p is None:
        return None
    return {"rgb": [round(x, 4) for x in p.inputs['Base Color'].default_value[:3]], "metal": round(p.inputs['Metallic'].default_value, 3),
            "rough": round(p.inputs['Roughness'].default_value, 3), "alpha": round(p.inputs['Alpha'].default_value, 3)}


def fill(m, v):
    """(Re)build m as one Principled BSDF with the values v."""
    m.use_nodes = True
    nt = m.node_tree
    nt.nodes.clear()
    p, o = nt.nodes.new('ShaderNodeBsdfPrincipled'), nt.nodes.new('ShaderNodeOutputMaterial')
    nt.links.new(p.outputs[0], o.inputs[0])
    o.location = (300, 0)
    p.inputs['Base Color'].default_value = (*v["rgb"], 1)
    p.inputs['Metallic'].default_value = v.get("metal", 0.0)
    p.inputs['Roughness'].default_value = v.get("rough", 0.5)
    p.inputs['Alpha'].default_value = v.get("alpha", 1.0)
    if v.get("alpha", 1.0) < 1:
        m.surface_render_method = 'BLENDED'
    return m


def viewport(m):
    v = values(m)
    if v:
        m.diffuse_color = (*v["rgb"], v["alpha"]); m.metallic = v["metal"]; m.roughness = v["rough"]


def family(n):
    return n.split(" - ")[0]


def geometry():
    """Fingerprint of every object's points, faces and place (materials left out; a mesh split into two equal copies is no change)."""
    h, seen = hashlib.sha1(), {}
    for o in sorted((o for o in bpy.data.objects if not o.library), key=lambda o: o.name):
        me = o.data if o.type == 'MESH' else None
        if me and me not in seen:
            c = np.empty(len(me.vertices) * 3, np.float32); me.vertices.foreach_get("co", c)
            l = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", l)
            seen[me] = hashlib.sha1(c.tobytes() + l.tobytes()).digest()
        h.update(o.name.encode() + np.array(o.matrix_world, np.float32).tobytes() + (seen[me] if me else b""))
    return h.hexdigest()


# ------------------------------------------------------------------ finishes
class Finishes:
    """The library's finishes (read from the library file), the extra ones it lacks and this robot's own."""

    def __init__(s):
        old = {m.name: m for m in bpy.data.materials}
        with bpy.data.libraries.load(paths.robot_materials(), link=False) as (a, b):
            names = list(a.materials)
            b.materials = list(names)  # Blender swaps the names in this list for the materials
        s.lib = {n: m for n, m in zip(names, b.materials) if m}
        s.val, s.redefined, s.origin = {}, [], {}
        for n, m in s.lib.items():
            v = values(m)
            if n in FIN["clear"]:
                v = FIN["clear"][n]; fill(m, v)
            if v is None:
                v = {"rgb": [round(x, 4) for x in m.diffuse_color[:3]], "metal": 0.0, "rough": 0.5, "alpha": 1.0}
            s.val[n] = v; s.origin[n] = "library"
        for src, d in (("extra", FIN["extra"]), ("robot", cfg.get("finishes", {}))):
            for n, v in d.items():
                if n == "about" or n in s.val:
                    if n != "about" and src == "robot" and any(abs(x - y) > 0.004 for x, y in zip(v["rgb"], s.val[n]["rgb"])):
                        log("PROBLEM: the colour list redefines the existing finish", n, "- ignored; give it a name of its own")
                    continue
                s.val[n] = {"metal": 0.0, "rough": 0.5, "alpha": 1.0, **v}; s.origin[n] = src
        # copies already in the file ("Plastic - Black", "Plastic - Black.003"): one datablock per finish, the library's
        s.mat = dict(s.lib)
        for on, m in old.items():
            base = re.sub(r"(\.\d{3})+$", "", on)
            if base in s.val and not CAD.match(on):
                v = values(m)
                if m.users and v and base not in FIN["clear"] and s.differs(v, s.val[base]):
                    s.redefined.append({"finish": on, "was": v, "library": s.val[base]})
                n = s.get(base)
                m.user_remap(n)
                bpy.data.materials.remove(m)
        for n, m in s.mat.items():
            m.name = n
            viewport(m)

    @staticmethod
    def differs(a, b):
        return max(abs(x - y) for x, y in zip(a["rgb"], b["rgb"])) > 0.01 or abs(a["metal"] - b["metal"]) > 0.05 or abs(a["rough"] - b["rough"]) > 0.1

    def get(s, n):
        if n not in s.mat:
            if n not in s.val:
                raise SystemExit(f"COLOUR PROBLEM: no finish called {n!r} (library, finishes.json, colours.json)")
            m = bpy.data.materials.new(n)
            fill(m, s.val[n]); s.mat[n] = m; m.name = n; viewport(m)
        return s.mat[n]

    def nearest(s, rgb, fam=None, metal=None):
        """(finish, distance) closest in colour. fam: a family that is preferred, or a tuple of the only ones allowed."""
        skip, only = set(FIN["special"]["names"]), fam if isinstance(fam, tuple) else None
        L, best = lab(rgb), None
        for n, v in s.val.items():
            if n in skip or v["alpha"] < 1 or s.origin[n] == "robot" or (only and family(n) not in only):
                continue
            d = float(np.linalg.norm(L - lab(v["rgb"])))
            c = d + (15 if fam and not only and family(n) != fam else 0) + (25 if metal is not None and (v["metal"] > 0.5) != metal else 0)
            if best is None or c < best[0]:
                best = (c, n, d)
        return best[1], best[2]


# ------------------------------------------------------------------ deciding
def cad_rgb(m):
    """The slot's CAD colour, linear (the numbers in the name are sRGB)."""
    if m and CAD.match(m.name):
        c = [float(x) for x in m.name.split("_")[:3]]
        return tuple(x / 12.92 if x <= 0.04045 else ((x + 0.055) / 1.055) ** 2.4 for x in c)
    v = values(m) if m else None
    return tuple(v["rgb"]) if v else tuple(m.diffuse_color[:3]) if m else (0.6, 0.6, 0.6)


def same_cad(text, m):
    if not m or not CAD.match(m.name):
        return False
    a = [float(x) for x in re.split(r"[ _]+", text.strip())[:3]]
    return all(abs(x - float(y)) < 0.006 for x, y in zip(a, m.name.split("_")[:3]))


def parents(o):
    out = []
    while o.parent:
        o = o.parent
        out.append(o.name)
    return " / ".join(out)


def size_mm(o):
    M, bb = np.array(o.matrix_world)[:3, :3], np.array(o.bound_box)
    d = bb.max(0) - bb.min(0)
    return sorted(float(d[k] * np.linalg.norm(M[:, k]) * 1000) for k in range(3))


def rule_hits(r, o, m):
    if "objects" in r and o.name not in r["objects"]:
        return False
    if "name" in r and not re.search(r["name"], part(o.name)):
        return False
    is_fin = m is not None and m.name in F.val
    if "was" in r:
        if m is None or not re.search(r["was"], m.name):
            return False
    elif is_fin:
        return False
    if "cad" in r and not same_cad(r["cad"], m):
        return False
    if "under" in r and not re.search(r["under"], parents(o)):
        return False
    if "size" in r and any(abs(a - b) > 2.0 for a, b in zip(sorted(r["size"]), size_mm(o))):
        return False
    return True


def decide(o, m, libpart):
    """(finish, from, why) for one material slot."""
    for r in cfg.get("parts", []):
        if r.get("finish") and rule_hits(r, o, m):
            return r["finish"], r.get("from", "owner"), r.get("photo") or r.get("why") or "colour list"
    w = words(o.name)
    if not libpart:
        for t, rx, fin in STRONG:
            if re.search(rx, w):
                return fin, "type", t
    if m is not None and m.name in F.val:
        return m.name, "library part" if libpart else "cad", "already a library finish"
    rgb = cad_rgb(m)
    s = srgb(rgb)
    grey = max(s) - min(s) < 0.06
    palette = any(all(abs(a - b) < 0.01 for a, b in zip(s, p)) for p in PALETTE)
    dark = max(s) < 0.33
    if libpart:  # the asset's own CAD-coloured faces (a Kraken's case): that colour is right, only the name isn't
        metal = bool(m and re.search(r"alumin|steel|metal", m.name, re.I))
        n, d = F.nearest(rgb, None if metal else "Plastic", metal)
        return n, "library part", f"nearest to the part's own colour ({d:.0f})"
    for t, rx, fin in TYPES:
        if not re.search(rx, w):
            continue
        written = next((f_ for f_, q in WRITTEN if re.search(q, w)), None)
        if written and t in ("nut, screw or rivet", "washer or shim", "standoff, shaft or tube stock", "spring", "gear"):
            return written, "name", "finish written in the part name"
        if fin == "rubber":
            return (F.nearest(rgb, ("Rubber",))[0] if not grey and not palette else "Rubber - Black"), "type", t
        if fin == "stock":
            if grey or palette:
                return ("Anodized Aluminum - Black" if dark else "Steel - Plain" if "steel" in w else AL), "type", t
            return F.nearest(rgb, ("Anodized Aluminum", "Powder Coat Aluminum"))[0], "cad", t
        if fin is None:
            return (F.nearest(rgb, ("Plastic",))[0] if not palette else "Plastic - Black"), "type" if not palette else "guess", t
        return fin, "type", t
    for f_, q in WRITTEN:
        if re.search(q, w):
            return f_, "name", "finish written in the part name"
    for k, r in cfg.get("cad", {}).items():
        if r.get("finish") and same_cad(k, m):
            if r.get("from") == "photo":  # seen on some parts of that colour, not on each of them
                return r["finish"], "cad", "CAD colour, checked on a photo: " + r.get("photo", "")
            return r["finish"], r.get("from", "cad"), "CAD colour " + k
    fam = next((v for k, v in WORDS.items() if re.search(rf"\b{k}\b", w)), None)
    if fam:
        return F.nearest(rgb, fam, fam in ("Steel", "Aluminum"))[0], "name", f"{fam} in the part name"
    d = size_mm(o)
    chunky = d[0] > 14 and REPORT.get(o.name, {}).get("method") == "decimate"
    if palette or (grey and not dark and max(s) > 0.4) or m is None:
        return ("Plastic - Black" if chunky and palette else AL), "guess", "the CAD colour is a default: material from the shape"
    if dark:
        return ("Plastic - Black" if chunky else "Anodized Aluminum - Black"), "cad", "dark in the CAD"
    n, dist = F.nearest(rgb, ("Plastic", "Anodized Aluminum", "Powder Coat Aluminum"))  # paint, anodising or plastic: never rubber
    return n, "cad" if dist < 25 else "guess", f"nearest to the CAD colour ({dist:.0f})"


# ------------------------------------------------------------------ slots
def slot_areas(o):
    me = o.data
    n = len(me.polygons)
    if not n:
        return {}
    a, i = np.empty(n), np.empty(n, np.int32)
    me.polygons.foreach_get("area", a); me.polygons.foreach_get("material_index", i)
    k = abs(o.matrix_world.determinant()) ** (2 / 3)
    b = np.bincount(np.clip(i, 0, None), a, max(len(o.material_slots), 1))
    return {j: float(x * k) for j, x in enumerate(b)}


def bumper_objects():
    rx = cfg.get("bumpers", {}).get("match") or r"(?i)bumpers?\b(?!.*(bracket|mount|channel|wood|plate|screw|bolt|toucher|rail|support))"
    return [o for o in MESH if visible(o) and re.search(rx, re.sub("_", " ", part(o.name)) if "match" not in cfg.get("bumpers", {}) else o.name)]


def fabric_name():
    f_ = cfg.get("bumpers", {}).get("fabric")
    return {"red": "Bumper Fabric - Red", "blue": "Bumper Fabric - Blue", "white": "Bumper Fabric - White"}.get(f_, f_)


def tidy_slots(me, users, first=()):
    """One slot per finish (each slot is a draw call in Unity), unused ones dropped; `first` finishes lead, in order."""
    if any(s.link == 'OBJECT' for o in users for s in o.material_slots) or not len(me.materials):
        return 0
    idx = np.empty(len(me.polygons), np.int32); me.polygons.foreach_get("material_index", idx)
    idx = np.clip(idx, 0, len(me.materials) - 1)
    old = list(me.materials)
    used = [old[i] for i in sorted(set(idx.tolist()))]
    new = [m for m in first] + [m for m in dict.fromkeys(used) if m not in first]
    if new == old:
        return 0
    lut = np.array([new.index(m) if m in new else 0 for m in old], np.int32)
    me.materials.clear()
    for m in new:
        me.materials.append(m)
    me.polygons.foreach_set("material_index", lut[idx])
    me.update()
    return len(old) - len(new)


# ------------------------------------------------------------------ what the CAD lacks
def lacks():
    """[(what, note)] of things robots carry that no part of this file looks like."""
    vis = [o for o in MESH if visible(o)]
    names = {o.name: words(o.name) for o in vis}
    has = lambda rx: [n for n, w in names.items() if re.search(rx, w)]
    out = []
    b = bumper_objects()
    if not b:
        like = {}  # nothing is called a bumper: long parts of bumper height on the robot's outline
        box = {o.name: np.array([[(o.matrix_world @ mathutils.Vector(c))[k] for k in range(3)] for c in o.bound_box]) for o in vis}
        if box:
            lo, hi = np.min([q.min(0) for q in box.values()], 0), np.max([q.max(0) for q in box.values()], 0)
            for n, q in box.items():
                d = np.sort(q.max(0) - q.min(0)) * 1000
                on = sum(abs(q.min(0) - lo) < .06) + sum(abs(q.max(0) - hi) < .06)
                if d[2] > 450 and on >= 2 and (90 < d[0] < 200 or (90 < d[1] < 200 and 50 < d[0])):
                    like[n] = [int(x) for x in d]
        out.append(("bumpers", "no part is called a bumper" + (f"; by size it could be {dict(list(like.items())[:6])} (set bumpers.match)" if like else "")))
    elif not any(len({s.material for s in o.material_slots}) > 1 for o in b) and not has(r"(bumper|team).*(number|text|letter)|^\d{2,5}$"):
        out.append(("bumper numbers", f"{len(b)} bumper parts, all one colour, no number or lettering part"))
    for what, rx in (("sponsor stickers", r"sponsor|sticker|decal|logo|vinyl"), ("net", r"\bnet(ting)?\b"),
                     ("signal light", r"signal light|\brsl\b|855pb|am-3583"), ("LED strip", r"\bleds?\b|blinkin|candle|ws28"),
                     ("wires and hoses", r"\bwires?\b|\bcables?\b|\bhose|wiring|harness"), ("battery", r"battery"),
                     ("radio", r"\bradio\b|wcp-1538|om5p|vh-109")):
        if not has(rx):
            out.append((what, "no part with such a name"))
    ok = set(cfg.get("lacks_ok", []))
    return [(a, n) for a, n in out if a not in ok]


def merge_alike(plan, area):
    """Fewer finishes: a finish that nobody asked for by name and that looks the same as a bigger one becomes that one."""
    A = collections.Counter()
    for k, (n, src, why) in plan.items():
        A[n] += area.get(k, 0.0)
    asked = {n for (n, src, why) in plan.values() if src in ("owner", "photo")}
    keep = tuple(FIN["keep_apart"]["prefixes"])
    cap, moved, tol = cfg.get("max_finishes", 24), {}, 4.0
    left = [n for n, _ in A.most_common()]
    while True:
        for n in reversed(left[:]):
            if n in asked or n.startswith(keep):
                continue
            v = F.val[n]
            for q in left:
                if q == n or q.startswith(keep) or family(q) != family(n) or F.val[q]["alpha"] < 1 or v["alpha"] < 1:
                    continue  # only within one material: black rubber never becomes black plastic
                if A[q] >= A[n] and np.linalg.norm(lab(F.val[q]["rgb"]) - lab(v["rgb"])) < tol:
                    moved[n] = q; A[q] += A[n]; left.remove(n)
                    break
        if len(left) <= cap or tol >= 8:
            break
        tol += 2.0  # still too many: accept slightly bigger differences
    for n in moved:
        while moved[n] in moved:
            moved[n] = moved[moved[n]]
    return {k: (moved.get(n, n), src, why) for k, (n, src, why) in plan.items()}, moved


# ------------------------------------------------------------------ main
MESH = [o for o in bpy.data.objects if o.type == 'MESH']
REPORT = {}
for cand in [os.path.join(d, "report.json") for d in (os.path.dirname(REP or ""), os.path.dirname(bpy.data.filepath)) if d]:
    if os.path.exists(cand) and not REPORT:
        with open(cand, encoding="utf-8") as f:
            REPORT = {r["object"]: r for r in json.load(f)["rows"]}
problems = []

if MODE == "draft":
    T, tot = {}, 0.0
    for o in MESH:
        if not visible(o):
            continue
        for i, a in slot_areas(o).items():
            m = o.material_slots[i].material if i < len(o.material_slots) else None
            tot += a
            if m and CAD.match(m.name):
                k = " ".join(f"{float(x):.3f}" for x in m.name.split("_")[:3])
                r = T.setdefault(k, [0.0, collections.Counter()]); r[0] += a; r[1][part(o.name)] += a
    cad = {}
    for k, (a, p) in sorted(T.items(), key=lambda x: -x[1][0]):
        s = tuple(float(x) for x in k.split())
        if any(all(abs(x - y) < 0.01 for x, y in zip(s, q)) for q in PALETTE):
            continue
        cad[k] = {"finish": None, "from": "", "_area": f"{100 * a / max(tot, 1e-9):.1f} %", "_parts": [n for n, _ in p.most_common(6)]}
    d = {"_help": "fill in finish and from (photo / owner / cad); see colour.py's header. Empty ones are decided by type, name and colour.",
         "bumpers": {"fabric": "red"}, "parts": [], "cad": cad, "_the CAD has no": [f"{a}: {n}" for a, n in lacks()]}
    if os.path.exists(CFG):
        CFG = CFG.replace(".json", ".draft.json")
    with open(CFG, "w", encoding="utf-8") as f:
        json.dump(d, f, indent=1, ensure_ascii=False)
    log("draft written:", CFG, "CAD colours", len(cad)); [log("CAD LACKS", a, "-", n) for a, n in lacks()]
    sys.stdout.flush(); os._exit(0)

geo0 = geometry()
F = Finishes()
for r in F.redefined:
    log("a library finish had been changed in this file, put back:", r["finish"])

if MODE == "learn":
    mine = {o.name: o for o in MESH if visible(o)}
    with bpy.data.libraries.load(args[2], link=True) as (a, b):
        b.objects = [n for n in a.objects if n in mine]
    want, weight = {}, {}
    for q in [q for q in b.objects if q and q.type == 'MESH']:
        o = mine[q.name]
        n, k = len(q.data.polygons), len(o.data.polygons)
        qa, qi = np.empty(n), np.empty(n, np.int32)
        q.data.polygons.foreach_get("area", qa); q.data.polygons.foreach_get("material_index", qi)
        names = [re.sub(r"(\.\d{3})+$", "", s.material.name) if s.material else "" for s in q.material_slots]
        names = [cfg.get("alias", {}).get(n, n) for n in names]
        if not names or not n:
            continue
        qi = np.clip(qi, 0, len(names) - 1)
        oi = np.zeros(k, np.int32); o.data.polygons.foreach_get("material_index", oi)
        A = slot_areas(o)
        for i in range(max(len(o.material_slots), 1)):
            sel = oi == i if n == k and len(o.material_slots) > 1 else np.ones(n, bool)  # same faces: slot by slot
            if sel.any():
                c = np.bincount(qi[sel], qa[sel], len(names))
                want[q.name, i] = names[int(c.argmax())]; weight[q.name, i] = A.get(i, 0.0)
    slot = lambda k: mine[k[0]].material_slots[k[1]].material if k[1] < len(mine[k[0]].material_slots) else None
    libmesh = {o.data for o in MESH if any(s.material and s.material.name in F.lib for s in o.material_slots)}
    now = lambda k: decide(mine[k[0]], slot(k), mine[k[0]].data in libmesh)
    unknown = sorted({n for n in want.values() if n not in F.val and not CAD.match(n)})
    votes = collections.defaultdict(collections.Counter)
    for k, n in want.items():
        m = slot(k)
        if n in F.val and m and CAD.match(m.name) and now(k)[1] in ("cad", "guess"):
            votes[" ".join(f"{float(x):.3f}" for x in m.name.split("_")[:3])][n] += weight[k]
    table = cfg.setdefault("cad", {})
    for c, v in sorted(votes.items(), key=lambda x: -sum(x[1].values())):
        if not table.get(c, {}).get("finish"):
            table[c] = {"finish": v.most_common(1)[0][0], "from": "delivered"}
    left = collections.defaultdict(lambda: collections.defaultdict(list))
    for k, n in want.items():
        if n in F.val and now(k)[0] != n:
            m = slot(k)
            c = " ".join(f"{float(x):.3f}" for x in m.name.split("_")[:3]) if m and CAD.match(m.name) else None
            left[part(k[0]), c, m.name if m and not c else None][n].append(k)
    # is that name (and colour) always this finish? else the exact objects
    seen = collections.defaultdict(set)
    for k, n in want.items():
        m = slot(k)
        seen[part(k[0]), " ".join(f"{float(x):.3f}" for x in m.name.split("_")[:3]) if m and CAD.match(m.name) else None].add(n)
    rules = collections.defaultdict(list)
    for (p, c, was), v in left.items():
        for n, ks in v.items():
            if len(seen[p, c]) == 1:
                rules[n, c, was].append(p)
            else:
                cfg.setdefault("parts", []).append({"objects": sorted({k[0] for k in ks}), **({"cad": c} if c else {}),
                                                    **({"was": "^" + re.escape(was) + "$"} if was else {}), "finish": n, "from": "delivered"})
    for (n, c, was), ps in sorted(rules.items(), key=lambda x: (x[0][0], str(x[0][1]))):
        rx = "|".join(re.escape(p).replace("\\ ", " ").replace("\\-", "-") for p in sorted(set(ps)))
        cfg.setdefault("parts", []).append({"name": f"^({rx})$", **({"cad": c} if c else {}), **({"was": "^" + re.escape(was) + "$"} if was else {}),
                                            "finish": n, "from": "delivered"})
    bad = [k for k, n in want.items() if n in F.val and now(k)[0] != n]
    with open(CFG, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=1, ensure_ascii=False)
    log("learned:", len(cfg["parts"]) if "parts" in cfg else 0, "part rules,", len(table), "CAD colours; slots still different:", len(bad), bad[:5])
    if unknown:
        log("PROBLEM: finishes in that file that neither the library nor the list has (add them under finishes):", unknown)
    sys.stdout.flush(); os._exit(0)

if MODE == "apply":
    bump = bumper_objects()
    if not REPORT:
        log("NOTE: no report.json of the pipeline beside the file or the output: dark blocks count as anodized plates, not as plastic")
    # text on the bumpers is new geometry on purpose: done first, the shape check starts after it
    if cfg.get("bumpers", {}).get("text"):
        import lettering
        for spec in cfg["bumpers"]["text"]:
            if not bump:
                problems.append(f"no bumper found for the text {spec['text']!r}: set bumpers.match")
                break
            if spec.get("font") and not os.path.isabs(spec["font"]):  # beside the colour list
                spec = {**spec, "font": os.path.join(os.path.dirname(os.path.abspath(CFG)), spec["font"])}
            lettering.letter(bump, {"finish": cfg["bumpers"].get("letters", "Bumper Fabric - White"), **cfg.get("frame", {}), **spec}, F.get)
        geo0 = geometry()
        MESH = [o for o in bpy.data.objects if o.type == 'MESH']
    for o in MESH:
        if not o.material_slots:
            o.data.materials.append(None)
    libmesh = {o.data for o in MESH if any(s.material and s.material.name in F.lib for s in o.material_slots)}
    libmesh |= {o.data for o in MESH if REPORT.get(o.name, {}).get("method") == "library"}
    plan, area, where = {}, {}, {}
    names = {b.name for b in bump}
    for o in MESH:
        A = slot_areas(o)
        big = max(A, key=A.get) if A else 0
        for i, s in enumerate(o.material_slots):
            k = (o.name, i)
            m = s.material
            if o.name in names and fabric_name():
                r = next((r for r in cfg.get("parts", []) if r.get("finish") and rule_hits(r, o, m)), None)
                if r:
                    plan[k] = (r["finish"], r.get("from", "owner"), "colour list")
                elif i == big or not (m and m.name.startswith("Bumper Fabric")):
                    plan[k] = ((fabric_name() if i == big else cfg["bumpers"].get("letters", "Bumper Fabric - White")),
                               cfg["bumpers"].get("from", "photo"), "bumpers")
                else:
                    plan[k] = (m.name, "owner", "lettering")
            else:
                plan[k] = decide(o, m, o.data in libmesh)
            area[k] = A.get(i, 0.0) if visible(o) else 0.0
    plan, moved = merge_alike(plan, area)
    # write: what most of a mesh's area wants goes on the mesh, exceptions onto their object
    users = collections.defaultdict(list)
    for o in MESH:
        users[o.data].append(o)
    for me, os_ in users.items():
        for i in range(len(me.materials)):
            v = collections.Counter()
            for o in os_:
                if i < len(o.material_slots):
                    v[plan[o.name, i][0]] += area[o.name, i] + (1e-9 if visible(o) else 1e-12)
            if not v:
                continue
            top = v.most_common(1)[0][0]
            me.materials[i] = F.get(top)
            for o in os_:
                s, n = o.material_slots[i], plan[o.name, i][0]
                s.link = 'DATA' if n == top else 'OBJECT'
                if n != top:
                    s.material = F.get(n)
    cut = 0
    fab = fabric_name()
    for me, os_ in users.items():
        first = ()
        if fab and any(o.name in names for o in os_):
            first = (F.get(fab),)
        cut += tidy_slots(me, os_, first)
    log("slots merged or dropped:", cut, " look-alikes merged:", moved)
    src_of = {}
    for (n, i), v in plan.items():
        q = src_of.setdefault((n, v[0]), v)
        if RANK.get(v[1], 9) > RANK.get(q[1], 9):
            src_of[n, v[0]] = v

if MODE == "transfer":
    with open(args[2], encoding="utf-8") as f:
        old = json.load(f)
    for n, v in old["all_finishes"].items():  # the robot's own finishes come from its report
        if n not in F.val:
            F.val[n] = v; F.origin[n] = "robot"
    keep = re.compile(args[5]) if len(args) > 5 else None
    said = {(q, g["finish"]): (g["finish"], g["from"], g["why"]) for g in old["groups"] for q in g["objects"]}
    src_of, by_hand, kept = {}, [], []
    with bpy.data.libraries.load(args[1], link=True) as (a, b):
        b.objects = [n for n in a.objects if n in {o.name for o in MESH}]
    new = {q.name: q for q in b.objects if q and q.type == 'MESH'}

    def rows(me):
        k = len(me.polygons)
        c, i = np.empty(k * 3, np.float32), np.empty(k, np.int32)
        me.polygons.foreach_get("center", c); me.polygons.foreach_get("material_index", i)
        return c, i
    done = {}
    for o in MESH:
        q = new.get(o.name)
        if (keep and keep.search(o.name)) or not q or not q.material_slots:
            (kept if keep and keep.search(o.name) else by_hand).append(o.name)
            continue
        want = [s.material.name if s.material else None for s in q.material_slots]
        if None in want or any(n not in F.val for n in want):
            by_hand.append(o.name); continue
        (c0, i0), (c1, i1) = rows(o.data), rows(q.data)
        i1 = np.clip(i1, 0, len(want) - 1)
        same = len(c0) == len(c1) and (not len(c0) or float(np.abs(c0 - c1).max()) < 2e-5)
        if not same and len({want[i] for i in i1}) > 1:
            by_hand.append(o.name); continue
        idx = i1 if same else np.zeros(len(i0), np.int32)
        names_ = want if same else [want[int(i1[0])]]
        key = (tuple(names_), idx.tobytes())
        if o.data in done and done[o.data] != key:  # two copies of one mesh that now differ in colour
            o.data = o.data.copy()
        if o.data not in done:
            for s in o.material_slots:
                s.link = 'DATA'
            o.data.materials.clear()
            for n in names_:
                o.data.materials.append(F.get(n))
            o.data.polygons.foreach_set("material_index", idx); o.data.update()
            done[o.data] = key
        for s in o.material_slots:
            s.link = 'DATA'
        for n in names_:
            if (o.name, n) in said:
                src_of[o.name, n] = said[o.name, n]
    for q in b.objects:
        if q:
            bpy.data.objects.remove(q)
    for me in [m for m in bpy.data.meshes if m.library]:
        bpy.data.meshes.remove(me)
    # parts that only the delivered file has, or that were edited: what the same part name got elsewhere, else as they are
    vote = collections.defaultdict(collections.Counter)
    for g in old["groups"]:
        vote[g["part"]][g["finish"], g["from"], g["why"]] += g["area"]
    for n in list(by_hand):
        o = bpy.data.objects[n]
        if len(o.material_slots) == 1 and len(vote.get(part(n), {})) == 1:
            v = next(iter(vote[part(n)]))
            if o.data.users > 1:
                o.data = o.data.copy()
            o.material_slots[0].link = 'DATA'; o.data.materials[0] = F.get(v[0]); src_of[n, v[0]] = v; by_hand.remove(n)
    for n in kept + by_hand:
        for s in bpy.data.objects[n].material_slots:
            if s.material:
                src_of[n, s.material.name] = (s.material.name, "delivered", "as in the delivered file")
    log("transferred:", len(MESH) - len(kept) - len(by_hand), "objects; kept on request:", len(kept), "; left as delivered (new or edited):", len(by_hand), by_hand[:6])

# ------------------------------------------------------------------ checks and report
fin, tot, cadleft, groups = collections.Counter(), 0.0, collections.Counter(), {}
by_from = collections.Counter()
for o in MESH:
    if not visible(o):
        continue
    for i, a in slot_areas(o).items():
        m = o.material_slots[i].material if i < len(o.material_slots) else None
        tot += a
        n = m.name if m else "(no material)"
        fin[n] += a
        if m is None or CAD.match(n) or n not in F.val:
            cadleft[n] += a
        if MODE in ("apply", "transfer") and a > 0:
            v = src_of.get((o.name, n), (n, "guess", ""))
            by_from[v[1]] += a
            g = groups.setdefault((part(o.name), n, v[1]), {"part": part(o.name), "finish": n, "from": v[1], "why": v[2], "area": 0.0, "objects": []})
            g["area"] += a
            if o.name not in g["objects"]:
                g["objects"].append(o.name)
if cadleft:
    problems.append(f"{100 * sum(cadleft.values()) / tot:.1f} % of the visible surface has no library finish: {[n for n, _ in cadleft.most_common(6)]}")
for n in fin:
    m = bpy.data.materials.get(n)
    v = values(m) if m else None
    if n in F.val and v is None:
        problems.append(f"{n} has no Principled BSDF: it loses colour and opacity in the FBX")
    elif n in F.val and F.differs(v, F.val[n]):
        problems.append(f"{n} differs from the library's")
    if n in F.val and v and F.val[n]["alpha"] < 1 and v["alpha"] >= 1:
        problems.append(f"{n} should be see-through and is not")
if MODE == "check" and F.redefined:
    problems.append("library finishes changed in this file: " + ", ".join(r["finish"] for r in F.redefined))
if MODE in ("apply", "transfer") and geometry() != geo0:
    problems.append("shapes or positions changed")
for m in list(bpy.data.materials):  # finishes nobody uses, CAD colours that are left over
    if m.users == 0 or (m.users == 1 and m.use_fake_user):
        bpy.data.materials.remove(m)
for l in list(bpy.data.libraries):
    bpy.data.libraries.remove(l)
twins = [m.name for m in bpy.data.materials if re.search(r"\.\d{3}$", m.name) and not CAD.match(m.name)]
if twins:
    problems.append(f"duplicate finishes {twins[:5]}")
G = sorted(groups.values(), key=lambda g: -g["area"])
for i, g in enumerate(G, 1):
    g["n"] = i; g["area"] = round(100 * g["area"] / max(tot, 1e-9), 3)
rep = {"finishes": {n: {"area": round(100 * a / max(tot, 1e-9), 2), "unity": FIN["unity"].get(n), **F.val.get(n, {}), "origin": F.origin.get(n)}
                    for n, a in fin.most_common()},
       "from": {k: round(100 * a / max(tot, 1e-9), 1) for k, a in by_from.most_common()}, "groups": G, "lacks": lacks(), "problems": problems,
       "all_finishes": F.val, "special": FIN["special"]["names"]}
if REP:
    with open(REP, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1, ensure_ascii=False)
log("finishes on visible parts:", len(fin), " decided by (% of visible surface):", rep["from"])
for a, n in rep["lacks"]:
    log("CAD LACKS", a, "-", n)
for p in problems:
    log("PROBLEM:", p)
if MODE in ("apply", "transfer"):
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=OUT, compress=True)
log("OK" if not problems else f"{len(problems)} PROBLEMS")
sys.stdout.flush()
os._exit(0 if not problems else 3)
