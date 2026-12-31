# Reads colours off a photo and names the finish they come closest to. Plain Python + ImageMagick.
#   python3 photo_colour.py <photo> <colours.report.json> [--white x,y,r[,reflectance]] "<label>:x,y,r[:<material words>]" ...
#           [--save <_work/photos/samples.json>] [--mark <out.png>]
# x,y,r = centre and radius in photo pixels of an evenly lit patch: no highlight, no shadow edge, no text.
# --white: something in the same light that is white or light grey for certain (bumper number, field tape, a white
# wall: 0.80 reflectance unless given; a grey card 0.18). Its tint and brightness are taken out of every sample; without
# it only the order light / dark and the hue family can be trusted, and stage lights make even the hue wrong.
# Material words ("metal", "rubber", "Powder Coat Aluminum", ...) keep the match within finishes that can be that part.
import json
import os
import re
import statistics as st
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from colours import KIND, dist, lab  # noqa: E402

a = sys.argv[1:]


def opt(k):
    if k in a:
        i = a.index(k)
        v = a[i + 1]
        del a[i:i + 2]
        return v


white, save, mark = opt("--white"), opt("--save"), opt("--mark")
photo, rep, spots = a[0], a[1], a[2:]
with open(rep, encoding="utf-8") as f:
    F = json.load(f)["all_finishes"]
lin = lambda v: v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4


def patch(x, y, r):
    """(median linear RGB, spread, clipped share) of the pixels around x, y."""
    x, y, r = int(x), int(y), max(int(r), 1)
    b = subprocess.run(["magick", photo, "-crop", f"{2 * r}x{2 * r}+{x - r}+{y - r}", "+repage", "-colorspace", "sRGB", "-depth", "8", "rgb:-"],
                       capture_output=True, check=True).stdout
    px = [b[i:i + 3] for i in range(0, len(b) - 2, 3)]
    if not px:
        raise SystemExit(f"no pixels at {x},{y} (radius {r}): outside the photo?")
    m = [lin(st.median(p[k] for p in px) / 255) for k in range(3)]
    s = max(st.pstdev(p[k] for p in px) for k in range(3))
    return m, s, sum(max(p) > 250 for p in px) / len(px)


gain, note = (1, 1, 1), "no white reference"
if white:
    w = [float(v) for v in white.split(",")]
    m, s, clip = patch(*w[:3])
    gain = [(w[3] if len(w) > 3 else 0.80) / max(v, 1e-3) for v in m]
    note = f"white patch {[round(v, 3) for v in m]}"
    if max(m) < .12 or s > 25:
        print("WARNING: the white patch is dark or uneven: is it really on something white? (see --mark)")
    if clip > .2:
        print("WARNING: the white patch is burnt out; brightness will read too dark, pick a dimmer white")
    if max(m) > 2.5 * min(m):
        print("WARNING: strongly coloured light: colours of this photo are not usable, take shapes and lettering only")
out, draw = [], []
if white:
    draw.append(f"fill none stroke cyan stroke-width 4 circle {w[0]},{w[1]} {w[0] + w[2]},{w[1]} fill cyan stroke none text {w[0] + w[2] + 6},{w[1]} 'white'")
for q in spots:
    name, xyr, *kind = q.split(":")
    x, y, r = [float(v) for v in xyr.split(",")]
    raw, spread, clip = patch(x, y, r)
    c = [min(v * g, 1.0) for v, g in zip(raw, gain)]
    k = kind[0].strip() if kind else ""
    fam = next((v for w_, v in KIND.items() if w_ in k.lower()), k) if k else None
    C = [(dist(c, v["rgb"]), n) for n, v in F.items() if v["alpha"] == 1 and not re.match("LED|April|Camera|Dots", n)
         and (not k or n.split(" - ")[0] == fam or (k == "metal" and v["metal"] > .5) or (k == "nonmetal" and v["metal"] <= .5))]
    C = sorted(C)[:3]
    L = lab(c)
    doubt = [t for t, bad in (("uneven patch", spread > 28), ("burnt out", clip > .2), ("no close finish: add one to the robot's list", not C or C[0][0] > 18)) if bad]
    s = "#" + "".join(f"{int(round(255 * (12.92 * v if v <= .0031308 else 1.055 * v ** (1 / 2.4) - .055))):02x}" for v in c)
    print(f"{name:28s} {s}  linear {[round(v, 3) for v in c]}  L {L[0]:.0f}  ->  " + ", ".join(f"{n} ({d:.0f})" for d, n in C) + (f"   DOUBT: {', '.join(doubt)}" if doubt else ""))
    out.append({"part": name, "photo": os.path.basename(photo), "at": [x, y, r], "rgb": [round(v, 4) for v in c], "finish": C[0][1] if C else None,
                "distance": round(C[0][0], 1) if C else None, "light": note, "doubt": doubt})
    draw.append(f"fill none stroke magenta stroke-width 4 circle {x},{y} {x + r},{y} fill magenta stroke none text {x + r + 6},{y} '{name}'")
if mark:
    subprocess.run(["magick", photo, "-pointsize", "36", "-draw", " ".join(draw).replace("%", ""), "-resize", "1600x1600>", mark], check=True)
if save:
    old = []
    if os.path.exists(save):
        with open(save, encoding="utf-8") as f:
            old = json.load(f)
    key = {(o["part"], o["photo"]) for o in out}
    with open(save, "w", encoding="utf-8") as f:
        json.dump([o for o in old if (o["part"], o["photo"]) not in key] + out, f, indent=1, ensure_ascii=False)
