# Colour helper without Blender.
#   python3 colours.py answer <_work dir> "12 is red, 14 and 15 are black anodized; 20 = Rubber - Blue" [report.json]
#        puts the owner's answers to the numbered colour sheet into _work/colours.json (first in the list, so they win)
#   python3 colours.py pick "<words>" <report.json> [current finish]      which finish those words mean
#   python3 colours.py finishes <report.json>                             every finish with its colour and material
# The report is the colours.report.json that colour.py wrote (newest run in _work unless given).
import glob
import json
import os
import re
import sys

COLOURS = {"black": (.012, .012, .012), "white": (.82, .82, .82), "red": (.45, .01, .01), "blue": (.01, .07, .45), "green": (.02, .30, .04),
           "yellow": (.75, .45, .01), "gold": (.55, .30, .04), "orange": (.75, .17, .01), "purple": (.12, .02, .30), "grey": (.20, .20, .20),
           "gray": (.20, .20, .20), "silver": (.55, .55, .55), "teal": (.01, .22, .25), "salmon": (.71, .12, .08), "brown": (.12, .05, .02)}
KIND = {"anodi": "Anodized Aluminum", "powder": "Powder Coat Aluminum", "paint": "Powder Coat Aluminum", "rubber": "Rubber", "plastic": "Plastic",
        "print": "Plastic", "steel": "Steel", "alumin": "Aluminum", "hdpe": "HDPE", "polycarb": "Polycarbonate", "clear": "Polycarbonate",
        "see-through": "Polycarbonate", "smoked": "Polycarbonate", "tinted": "Polycarbonate", "bumper": "Bumper Fabric", "fabric": "Bumper Fabric",
        "belt": "Timing", "pulley": "Timing", "wood": "Wood", "brass": "Brass", "bronze": "Bronze", "metal": "Aluminum"}
# the same colour word on another material: what a red version of this material is
TINT = {"Aluminum": ("Anodized Aluminum", "Powder Coat Aluminum"), "Steel": ("Powder Coat Aluminum", "Anodized Aluminum"),
        "Anodized Aluminum": ("Anodized Aluminum", "Powder Coat Aluminum"), "Powder Coat Aluminum": ("Powder Coat Aluminum", "Anodized Aluminum")}


def lab(c):
    M = ((0.4124, 0.3576, 0.1805), (0.2126, 0.7152, 0.0722), (0.0193, 0.1192, 0.9505))
    v = [sum(a * b for a, b in zip(r, c)) / w for r, w in zip(M, (0.9505, 1.0, 1.089))]
    q = [x ** (1 / 3) if x > 0.008856 else 7.787 * x + 16 / 116 for x in v]
    return 116 * q[1] - 16, 500 * (q[0] - q[1]), 200 * (q[1] - q[2])


def dist(a, b):
    return sum((x - y) ** 2 for x, y in zip(lab(a), lab(b))) ** .5


def pick(words, F, now=None):
    """Finish meant by the owner's words: its name, or colour + material (material = the part's own when not said)."""
    w = words.strip().strip(".").lower()
    for n in F:
        if n.lower() == w or re.sub(r"[^a-z]", "", n.lower()) == re.sub(r"[^a-z]", "", w):
            return n
    fam = next((v for k, v in KIND.items() if k in w), None)
    col = next((c for k, c in COLOURS.items() if re.search(rf"\b{k}\b", w)), None)
    if fam == "Timing":
        return "Timing - HTD Belt" if "belt" in w else "Timing - Pulley"
    if fam == "Polycarbonate":
        return "Polycarbonate - Transparent Black" if re.search("black|smoke|tint|dark", w) else "Polycarbonate - Cloudy" if re.search("cloud|frost|milk", w) else "Polycarbonate - Transparent"
    if col is None:
        plain = {"Aluminum": "Aluminum - Plain", "Steel": "Steel - Plain", "Rubber": "Rubber - Black", "Plastic": "Plastic - Black"}
        c = [plain.get(fam)] + [n for n in F if fam and n.split(" - ")[0] == fam]
        return next((n for n in c if n in F), None)
    mine = (now or "Plastic").split(" - ")[0]
    fams = (fam,) if fam and fam != "Aluminum" else TINT.get(fam or mine, (mine, "Plastic"))
    for f in (*fams, None):
        c = sorted((dist(col, v["rgb"]), n) for n, v in F.items() if v["alpha"] == 1 and (n.split(" - ")[0] == f if f else True)
                   and (f or not re.match("Timing|LED|April|Camera", n)))
        if c and c[0][0] < 32:
            return c[0][1]
    return None


def newest(work):
    c = glob.glob(os.path.join(glob.escape(work), "*", "colours.report.json")) + glob.glob(os.path.join(glob.escape(work), "colours.report.json"))
    if not c:
        raise SystemExit("no colours.report.json under " + work)
    return max(c, key=os.path.getmtime)


def answer(work, text, rep=None):
    rep = rep or newest(work)
    with open(rep, encoding="utf-8") as f:
        R = json.load(f)
    p = os.path.join(work, "colours.json")
    cfg = {}
    if os.path.exists(p):
        with open(p, encoding="utf-8") as f:
            cfg = json.load(f)
    F, G = R["all_finishes"], {g["n"]: g for g in R["groups"]}
    names = {}
    for g in R["groups"]:
        names.setdefault(g["part"], []).append(g["n"])
    new, bad = [], []
    # "12 is red, 14 and 15 are black": every run of numbers owns the words up to the next number ("3d" in "black 3d print" is a word)
    N = r"#?\d+(?![\da-z])"
    for m in re.finditer(rf"((?:{N}(?:\s*(?:-|to)\s*{N})?(?:\s*(?:,|&|and|\+)\s*(?={N}))?\s*)+)(?:is|are|=|:|should be|->)?\s*((?:[^\d;]|\d+[a-z])+?)(?=[,;.]?\s*(?:and\s+)?{N}|[;.\n]|$)", text, re.I):
        nums = []
        for a, b in re.findall(r"(\d+)(?:\s*(?:-|to)\s*(\d+))?", m[1]):
            nums += range(int(a), int(b or a) + 1)
        for n in nums:
            g = G.get(n)
            fin = pick(m[2], F, g and g["finish"])
            if g is None or fin is None:
                bad.append(f"{n} {m[2].strip()!r}: " + ("no such number" if g is None else "no finish like that"))
                continue
            generic = len(names[g["part"]]) > 1 or re.fullmatch(r"(part|body|solid|mesh)[ _]?\d*(-mirrored)?", g["part"], re.I)
            r = {"objects": g["objects"]} if generic else {"name": "^" + re.escape(g["part"]).replace("\\ ", " ") + "$"}
            new.append({**r, "was": ".", "finish": fin, "from": "owner", "why": f"owner: {m[2].strip()}"})
            print(f"{n:4d}  {g['part'][:50]:50s} {g['finish']} -> {fin}")
    cfg["parts"] = new + cfg.get("parts", [])
    if new:
        with open(p, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=1, ensure_ascii=False)
    for b in bad:
        print("NOT UNDERSTOOD", b)
    print(len(new), "answers written to", p)
    return not bad


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["answer"]:
        sys.exit(0 if answer(a[1], a[2], a[3] if len(a) > 3 else None) else 1)
    with open(a[2] if a[0] == "pick" else a[1], encoding="utf-8") as f:
        F = json.load(f)["all_finishes"]
    if a[0] == "pick":
        print(pick(a[1], F, a[3] if len(a) > 3 else None))
    else:
        for n, v in sorted(F.items()):
            print(f"{n:36s} rgb {v['rgb']} metal {v['metal']} rough {v['rough']} alpha {v['alpha']}")
