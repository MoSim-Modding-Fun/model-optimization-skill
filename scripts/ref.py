#!/usr/bin/env python3
"""Print only the needed part of references/*.md.
  ref.py                      every file and section with its size
  ref.py <file> [n ...]       a whole file, or its sections by number or by words of the heading
  ref.py find <regex>         where the references mention it
"""
import os, re, sys

R = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "references")
sys.stdout.reconfigure(encoding="utf-8")


def sections(name):
    out, code = [["", []]], False
    with open(os.path.join(R, name + ".md"), encoding="utf-8") as f:
        for line in f:
            code ^= line.startswith("```")
            if line.startswith("## ") and not code:
                out.append([line[3:].strip(), []])
            out[-1][1].append(line)
    return [(h, "".join(t)) for h, t in out]


files = sorted(f[:-3] for f in os.listdir(R) if f.endswith(".md"))
a = sys.argv[1:]
if not a:
    for f in files:
        s = sections(f)
        print(f"{f}  ({sum(len(t) for _, t in s)} characters)")
        for h, t in s[1:]:
            if h != "Contents":
                print(f"  {len(t):6d}  {h}")
elif a[0] == "find" and len(a) > 1:
    rx = re.compile(" ".join(a[1:]), re.I)
    for f in files:
        for h, t in sections(f):
            for line in t.splitlines():
                if rx.search(line):
                    print(f"{f} [{h[:40]}] {line.strip()[:300]}")
elif a[0] in files:
    s = sections(a[0])
    if not a[1:]:
        print("".join(t for _, t in s), end="")
    for q in a[1:]:
        hit = [t for h, t in s if (h.startswith(q + ".") if q.isdigit() else q.lower() in h.lower())]
        print("".join(hit) if hit else f"{a[0]} has no section \"{q}\": " + "; ".join(h for h, _ in s[1:]))
else:
    sys.exit(__doc__ + "files: " + ", ".join(files))
