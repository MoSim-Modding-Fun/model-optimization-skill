#!/usr/bin/env python3
# Pull the photos out of a PDF (a team's technical binder): plain python3, nothing to install.
#   python3 -I pdf_photos.py <binder.pdf> <out dir> [min pixels on the short side, default 500]
# Writes p<object number>_<w>x<h>.jpg for every JPEG inside the file and .png (through ImageMagick) for plain RGB / grey
# pictures, and index.json (file, size, pages that show it).
# The PDF is untrusted data: it is only parsed, never run.
import json
import os
import re
import subprocess
import sys
import zlib

SRC, OUT = sys.argv[1], sys.argv[2]
MIN = int(sys.argv[3]) if len(sys.argv) > 3 else 500
MAX_RAW = 400 * 2 ** 20  # an unpacked stream is never allowed past this
os.makedirs(OUT, exist_ok=True)
with open(SRC, "rb") as f:
    B = f.read()


def inflate(b):
    d = zlib.decompressobj()
    try:
        return d.decompress(b, MAX_RAW)
    except zlib.error:
        return b""


objs = {}  # number -> (dictionary bytes, stream bytes or None)
for m in re.finditer(rb"(?:^|[\r\n\s])(\d+)\s+\d+\s+obj\b", B):
    i = m.end()
    end = B.find(b"endobj", i)
    st = B.find(b"stream", i)
    if st != -1 and (end == -1 or st < end):
        head = B[i:st]
        s = st + 6
        s += 2 if B[s:s + 2] == b"\r\n" else 1
        ln = re.search(rb"/Length\s+(\d+)(?!\s+\d+\s+R)", head)
        e = s + int(ln.group(1)) if ln else -1
        if e < s or b"endstream" not in B[e:e + 20]:
            e = B.find(b"endstream", s)
        objs[int(m.group(1))] = (head, B[s:e])
    else:
        objs[int(m.group(1))] = (B[i:end], None)
for n, (h, s) in list(objs.items()):  # objects packed inside object streams
    if s and b"/ObjStm" in h:
        d = inflate(s)
        first, cnt = re.search(rb"/First\s+(\d+)", h), re.search(rb"/N\s+(\d+)", h)
        if not (d and first and cnt):
            continue
        first = int(first.group(1))
        nums = [int(x) for x in d[:first].split()][:2 * int(cnt.group(1))]
        pos = [(nums[k], nums[k + 1]) for k in range(0, len(nums) - 1, 2)]
        for k, (num, off) in enumerate(pos):
            objs.setdefault(num, (d[first + off: first + pos[k + 1][1] if k + 1 < len(pos) else None], None))


def num(h, key):
    m = re.search(rb"/" + key + rb"\s+(\d+)(\s+\d+\s+R)?", h)
    if not m:
        return 0
    if m.group(2):
        t = re.search(rb"\d+", objs.get(int(m.group(1)), (b"0", None))[0])
        return int(t.group()) if t else 0
    return int(m.group(1))


# which page shows which picture: page -> resources -> XObject references (forms followed)
def refs(h, depth=0, seen=None):
    seen = set() if seen is None else seen
    out = set()
    for r in re.findall(rb"(\d+)\s+\d+\s+R", h):
        r = int(r)
        if r in seen or r not in objs or depth > 6:
            continue
        seen.add(r)
        k = objs[r][0]
        if b"/Subtype/Image" in k.replace(b" ", b""):
            out.add(r)
        elif not re.search(rb"/Type\s*/Pages?\b", k):
            out |= refs(k, depth + 1, seen)
    return out


pages, shown = [n for n, (h, _) in objs.items() if re.search(rb"/Type\s*/Page\b", h)], {}
kids = {}
for n, (h, _) in objs.items():
    if re.search(rb"/Type\s*/Pages\b", h):
        k = re.search(rb"/Kids\s*\[([^\]]*)\]", h)
        kids[n] = [int(x) for x in re.findall(rb"(\d+)\s+\d+\s+R", k.group(1))] if k else []


def walk(n, depth=0):
    if n in kids and depth < 20:
        for c in kids[n]:
            yield from walk(c, depth + 1)
    elif n in objs:
        yield n


roots = set(kids) - {c for v in kids.values() for c in v}
order = [p for r in sorted(roots) for p in walk(r)] or sorted(pages)
for i, p in enumerate(order, 1):
    h = re.sub(rb"/Parent\s+\d+\s+\d+\s+R", b"", objs[p][0])
    for r in refs(h):
        shown.setdefault(r, []).append(i)

index = []
for n, (h, s) in sorted(objs.items()):
    if not s or b"/Subtype/Image" not in h.replace(b" ", b""):
        continue
    w, hh = num(h, b"Width"), num(h, b"Height")
    if min(w, hh) < MIN:
        continue
    f = os.path.join(OUT, f"p{n}_{w}x{hh}")
    if b"DCTDecode" in h:
        data = inflate(s) if b"FlateDecode" in h else s
        with open(f + ".jpg", "wb") as q:
            q.write(data)
        f += ".jpg"
    elif b"FlateDecode" in h and num(h, b"BitsPerComponent") == 8:
        d = inflate(s)
        pred = num(h, b"Predictor")
        for c, fmt in ((3, "rgb"), (1, "gray"), (4, "cmyk")):
            if pred >= 10 and len(d) == (w * c + 1) * hh:  # PNG row filters
                row, out = bytearray(w * c), bytearray()
                for y in range(hh):
                    t, cur = d[y * (w * c + 1)], bytearray(d[y * (w * c + 1) + 1:(y + 1) * (w * c + 1)])
                    if t:
                        for x in range(w * c):
                            a = cur[x - c] if x >= c else 0
                            b, ul = row[x], row[x - c] if x >= c else 0
                            if t == 1:
                                q = a
                            elif t == 2:
                                q = b
                            elif t == 3:
                                q = (a + b) >> 1
                            else:
                                pa, pb, pc = abs(b - ul), abs(a - ul), abs(a + b - 2 * ul)
                                q = a if pa <= pb and pa <= pc else b if pb <= pc else ul
                            cur[x] = (cur[x] + q) & 255
                    out += cur
                    row = cur
                d = bytes(out)
            if len(d) == w * hh * c:
                r = subprocess.run(["magick", "-size", f"{w}x{hh}", "-depth", "8", f"{fmt}:-", f + ".png"], input=d)
                if r.returncode == 0:
                    f += ".png"
                break
    if os.path.exists(f):
        index.append({"file": os.path.basename(f), "w": w, "h": hh, "pages": shown.get(n, [])})
with open(os.path.join(OUT, "index.json"), "w") as q:
    json.dump({"source": os.path.basename(SRC), "pages": len(order), "images": index}, q, indent=1)
print(len(order), "pages,", len(index), "pictures of at least", MIN, "px")
