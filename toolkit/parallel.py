# Workers and the per-part cache of pipeline.py. run.py sets this up; without these variables pipeline.py runs in one
# process, as it always did.
#   SIMPLIFY_JOBS=6:2      planning / simplifying over 6 extra Blenders with 2 threads each
#   SIMPLIFY_PLAN_DIR      scratch folder of this run (worker files and logs)
#   SIMPLIFY_CACHE         folder kept between runs: finished parts (parts/, index.pkl) and motor fits (fits/)
#   SIMPLIFY_ROLE          set by the main process for its workers: plan:k/n or prep:k/n
# The main process plans the library swaps and fits the motors while the workers plan everything else; later the
# "decimate" parts are shared out the same way from a checkpoint of the scene.
#
# When a cached part is used again. Planning a part looks at its neighbours (is a bolt in this hole, can it be seen from
# outside), so a changed neighbour must count as a change. A planned part is reused only if all of this is the same:
#   the toolkit's geometry code, the Blender version, every mesh and position in the CAD (all of them, so no neighbour
#   can go stale), the floor, the clear parts, and every setting that can reach this part: the entries of per-part
#   tables under its own names, and all other settings in full.
# A simplified ("decimate") part is reused only if its own mesh, plan entry and settings are the same and so is every
# object within 1 mm of it, or the whole scene when its hole rule also looks for visible holes.
# Anything not understood counts as changed. SIMPLIFY_CACHE unset, or run.py --no-cache, redoes everything.
import collections
import hashlib
import json
import os
import pickle
import shutil
import subprocess
import sys
import time
import types

import bpy
import mathutils
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CODE = ("pipeline.py", "parallel.py", "build.py", "geo.py", "rays.py", "align.py", "libcombo.py", "shading.py", "remodel.py",
        "majlathe.py", "clean_remodel.py", "chainloop.py")
# settings that are tables of parts: only the entries under a part's own names matter to it
KEYED = {"FORCE_METHOD", "DECIMATE_RATIO", "LATHE_TOL_MM", "PLATE_TOL", "LATHE_INSET", "KEEP_AS_IS", "REBUILD_KEEP_ALL_HOLES",
         "WHEEL_SECTION", "EYEBOLTS", "SPRINGS", "ROUND_EXTRA", "DECIMATE_KEEP_HOLES", "NORMALS_PARITY", "TUBE_FILL_IRREGULAR",
         "NO_FLOOR_OCCLUSION", "LIB_CAD_COLOURS"}
# settings only the main process uses, after or outside planning (it does that work again on every run), or that are
# already in the scene hash (the welded, prepared meshes; the groups; the clear parts; the head-cylinder set)
MAIN_ONLY = {"LIB_RULES", "LIB_ASSEMBLIES", "LIB_EMPTY_IDENTITY", "LIB_IDENTITY", "LIB_IDENTITY_MOTORS", "LIB_COMBOS",
             "LIMELIGHT_PARTS", "LIB_FLIP", "LIB_NUDGE_MM", "LIB_MAX_MM", "LIB_EXACT_FIT", "LIB_EXACT_TOL_MM", "LIB_KEEP_HEAVIER",
             "LIB_ABSORB", "KRAKEN_ASSET", "KRAKEN_CAP", "SHADE_EXTRA", "SHADE_SKIP", "SHADE_LATHE", "DISSOLVE_DEG_PARTS",
             "LATHE_DISSOLVE_DEG", "REVIEW_AFTER", "EXTRA_HIDDEN", "EXTRA_DUPLICATES", "EXTRA_BARELY", "MESH_PREP", "PRE_WELD_M",
             "EXPLODE", "VIEWS", "COLOURS", "SEE_THROUGH_GROUPS", "FLOOR_Z", "HEAD_CYL_NO_OCCLUDE"}
RESULTS = ("part", "group_of", "is_tube", "is_chain", "is_belt")  # functions: what they answer for the part counts
STATE = ("DUP", "HID_A", "HID_B", "BARELY", "REPLACED", "ASM_TARGET")
LIGHT = 400_000  # work (tris + 3000 per part) the main process does itself instead of starting workers
KEEP_RUNS = 6


def tris_of(me):
    return len(me.loops) - 2 * len(me.polygons)


def digest(*a):
    h = hashlib.blake2b(digest_size=16)
    for x in a:
        h.update(x if isinstance(x, bytes) else repr(x).encode())
        h.update(b"|")
    return h.hexdigest()


def names_in(code):
    out = set(code.co_names)
    for c in code.co_consts:
        if isinstance(c, types.CodeType):
            out |= names_in(c)
    return out


def stable(v, depth=0):
    """A text for a setting that is the same in every process and changes when the setting does."""
    if depth > 12:
        return "deep"
    if isinstance(v, (str, int, float, bool, type(None), bytes)):
        return repr(v)
    if isinstance(v, dict):
        return "{" + ",".join(sorted(stable(k, depth + 1) + ":" + stable(x, depth + 1) for k, x in v.items())) + "}"
    if isinstance(v, (set, frozenset)):
        return "s" + ",".join(sorted(stable(x, depth + 1) for x in v))
    if isinstance(v, (list, tuple)):
        return "[" + ",".join(stable(x, depth + 1) for x in v) + "]"
    if isinstance(v, types.CodeType):
        return f"code({v.co_code.hex()},{stable(v.co_names, depth + 1)},{stable(v.co_consts, depth + 1)})"
    if isinstance(v, types.FunctionType):
        cells = [c.cell_contents for c in (v.__closure__ or ())]
        # what it reads from its config file counts too (tables, helper functions); toolkit modules are in code_key
        names = [n for n in sorted(names_in(v.__code__)) if n in v.__globals__ and not isinstance(v.__globals__[n], types.ModuleType)]
        reads = [] if depth > 6 else [(n, stable(v.__globals__[n], depth + 1)) for n in names if v.__globals__[n] is not v]
        return f"fn({stable(v.__code__, depth + 1)},{stable(v.__defaults__, depth + 1)},{stable(cells, depth + 1)},{digest(reads)})"
    if isinstance(v, np.ndarray):
        return digest(v.shape, v.tobytes())
    if isinstance(v, (mathutils.Vector, mathutils.Matrix)):
        return repr(v)
    if hasattr(v, "pattern"):  # compiled regex
        return f"re({v.pattern!r},{v.flags})"
    if isinstance(v, type):
        return v.__qualname__
    return type(v).__name__


def mesh_hash(me):
    h = hashlib.blake2b(digest_size=16)

    def add(col, attr, dtype, n=1):
        a = np.empty(len(col) * n, dtype)
        col.foreach_get(attr, a)
        h.update(a.tobytes())
    add(me.vertices, "co", np.float32, 3)
    add(me.loops, "vertex_index", np.int32)
    add(me.polygons, "loop_start", np.int32)
    add(me.polygons, "material_index", np.int32)
    h.update(repr([m.name if m else None for m in me.materials]).encode())
    h.update(repr(sorted((a.name, a.domain, a.data_type) for a in me.attributes if not a.name.startswith("."))).encode())
    for n in ("sharp_edge", "sharp_face"):
        if n in me.attributes:
            add(me.attributes[n].data, "value", bool)
    return h.hexdigest()


# ------------------------------------------------------------------ plan entries <-> files
def enc(v, ms):
    if isinstance(v, bpy.types.Mesh):
        if v not in ms:
            ms.append(v)
        return ("@mesh", ms.index(v))
    if isinstance(v, bpy.types.ID):
        raise TypeError(f"plan entry holds a datablock {v!r}")
    if isinstance(v, (mathutils.Vector, mathutils.Matrix)):
        return ("@" + type(v).__name__, [list(r) if isinstance(v, mathutils.Matrix) else r for r in v])
    if isinstance(v, dict):
        return {k: enc(x, ms) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return type(v)(enc(x, ms) for x in v)
    return v


def dec(v, ms):
    if isinstance(v, tuple) and len(v) == 2 and isinstance(v[0], str) and v[0].startswith("@"):
        return ms[v[1]] if v[0] == "@mesh" else getattr(mathutils, v[0][1:])(v[1])
    if isinstance(v, dict):
        return {k: dec(x, ms) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return type(v)(dec(x, ms) for x in v)
    return v


def pack(items, base, tag):
    """Write {part: (entry, extra meshes)} as <base>.blend + <base>.pkl. Meshes get unique tags in the file."""
    rec, all_ms, old = {}, [], []
    for m, (e, extra) in items.items():
        ms = list(extra)
        rec[m] = {"e": enc(e, ms), "ms": ms}
        all_ms += [x for x in ms if x not in all_ms]
    for x in all_ms:
        old.append((x, x.name))
    tags = {}
    for i, x in enumerate(all_ms):
        x.name = f"{tag}_{i}"
        tags[x] = x.name
    if all_ms:
        bpy.data.libraries.write(base + ".blend", set(all_ms), fake_user=True)
    name = dict((x, n) for x, n in old)
    for r in rec.values():
        ms = r.pop("ms")
        r["tags"] = [tags[x] for x in ms]
        r["names"] = [name[x] for x in ms]
        r["mats"] = [[q and q.name for q in x.materials] for x in ms]
        r["file"] = base + ".blend" if ms else None
    for x, n in old:
        x.name = n
    with open(base + ".pkl.tmp", "wb") as f:
        pickle.dump(rec, f)
    os.replace(base + ".pkl.tmp", base + ".pkl")
    return rec


def unpack(rec):
    """{part: record} -> {part: (entry, [meshes])}; every file is opened once, materials go back to this file's own."""
    files = collections.defaultdict(list)
    for r in rec.values():
        if r["file"]:
            files[r["file"]] += [t for t in r["tags"] if t not in files[r["file"]]]
    got = {}
    for f, tags in files.items():
        with bpy.data.libraries.load(f) as (a, b):
            b.meshes = list(tags)
        for t, m in zip(tags, b.meshes):
            if m is None:
                raise RuntimeError(f"{t} missing in {f}")
            got[f, t] = m
    out, done = {}, set()
    for p, r in rec.items():
        ms = [got[r["file"], t] for t in r["tags"]]
        for m, n, mt in zip(ms, r["names"], r["mats"]):
            if m in done:
                continue
            done.add(m)
            m.use_fake_user = False
            m.name = n
            for i, x in enumerate(mt):
                m.materials[i] = bpy.data.materials.get(x) if x else None
        out[p] = (dec(r["e"], ms), ms)
    drop_copies()
    return out


def drop_copies():
    for m in [m for m in bpy.data.materials if m.users == 0 and m.name[-4:-3] == "." and m.name[:-4] in bpy.data.materials]:
        bpy.data.materials.remove(m)


def shares(names, cost, n):
    """Even split, heaviest first."""
    load, own = [0.0] * n, {}
    for m in sorted(names, key=lambda m: (-cost(m), m)):
        k = load.index(min(load))
        own[m] = k
        load[k] += cost(m) + 3000
    return own


class Par:
    def __init__(s, g):
        s.g = g
        r = os.environ.get("SIMPLIFY_ROLE", "")
        s.role, s.k, s.n = "main", -1, 0
        if r:
            s.role, x = r.split(":")
            s.k, s.n = map(int, x.split("/"))
        j = os.environ.get("SIMPLIFY_JOBS", "")
        s.jobs, s.threads = (int(j.split(":")[0]), j.split(":")[1]) if j and s.role == "main" else (0, "2")
        s.on = bool(s.jobs) or s.role != "main"
        s.old, s.answers = {}, {}  # small answers that depend on one mesh only: last runs' and this run's
        s.dir, s.cache = os.environ.get("SIMPLIFY_PLAN_DIR"), os.environ.get("SIMPLIFY_CACHE")
        s.own, s.hits, s.keys, s.procs, s.mh, s.index, s.stamp = {}, {}, {}, [], {}, {}, time.strftime("%Y%m%d-%H%M%S")
        if not s.on:
            return
        os.makedirs(s.dir, exist_ok=True)
        if s.role == "main" and s.cache:
            os.makedirs(os.path.join(s.cache, "parts"), exist_ok=True)
            try:
                with open(os.path.join(s.cache, "index.pkl"), "rb") as f:
                    s.index = pickle.load(f)
            except (OSError, EOFError, pickle.UnpicklingError):
                s.index = {}
            s.index = {k: r for k, r in s.index.items() if not r["file"] or os.path.exists(r["file"])}
            try:
                with open(os.path.join(s.cache, "answers.pkl"), "rb") as f:
                    s.old = pickle.load(f)
            except (OSError, EOFError, pickle.UnpicklingError):
                pass
        if s.role == "main" and not s.index:  # nothing to reuse: the workers start while this process still sets up
            s.start("plan", s.jobs, bpy.data.filepath)

    def ask(s, key, fn):
        """fn(), or what it said last time for the same key (one mesh and the code that looks at it)."""
        k = digest(s.code_key(), *key)
        s.answers[k] = s.old[k] if k in s.old else fn()
        return s.answers[k]

    def weld(s, me, dist):
        """build.weld, skipped for a mesh an earlier run already found to have nothing to weld."""
        weld = s.g["build"].weld
        if s.role != "main" or not s.cache:
            return weld(me, dist)
        k = digest(s.code_key(), "weld", s.hash_of(me), dist)
        if s.old.get(k):
            s.answers[k] = True
            return 0
        n = weld(me, dist)
        if n:
            s.mh.pop(me.name)
        else:
            s.answers[k] = True
        return n

    # -------------------------------------------------------------- processes
    def start(s, role, n, blend):
        for k in range(n):
            env = dict(os.environ, SIMPLIFY_ROLE=f"{role}:{k}/{n}")
            env.pop("SIMPLIFY_JOBS", None)
            log = open(os.path.join(s.dir, f"{role}.{k}.log"), "w")
            cmd = [bpy.app.binary_path, "-b", "--factory-startup", "-t", s.threads, blend, "--python-exit-code", "9", "--python",
                   os.path.join(HERE, "pipeline.py")] + sys.argv[sys.argv.index("--"):]
            s.procs.append((role, k, subprocess.Popen(cmd, env=env, stdout=log, stderr=subprocess.STDOUT)))

    def collect(s, role):
        bad = [(k, p.returncode) for r, k, p in s.procs if r == role and (p.wait() or not os.path.exists(s.path(role, k) + ".pkl"))]
        n = sum(r == role for r, _, _ in s.procs)
        s.procs = [q for q in s.procs if q[0] != role]
        if bad:
            raise RuntimeError(f"{role} workers failed (number, exit code): {bad}; see {s.dir}/{role}.<number>.log")
        rec = {}
        for k in range(n):
            with open(s.path(role, k) + ".pkl", "rb") as f:
                rec.update(pickle.load(f))
        return rec

    def path(s, role, k):
        return os.path.join(s.dir, f"{role}.{k}")

    def leave(s, items):
        """Worker: hand the results over and stop."""
        import sysmem
        pack(items, s.path(s.role, s.k), f"P{s.role}{s.k}")
        s.g["log"]("worker done:", s.role, s.k, len(items), "parts, peak", round(sysmem.peak_rss_mb()), "MB")
        sys.stdout.flush()
        os._exit(0)

    # -------------------------------------------------------------- what a part depends on
    def names_of(s, m, objs):
        return {m, *(o.name for o in objs), *(s.g["part"](o) for o in objs)}

    def settings_key(s, m, objs):
        cfg = s.g["cfg"]
        if not hasattr(s, "_whole"):
            s._whole = digest(*[(k, stable(v)) for k, v in sorted(vars(cfg).items())
                                if not k.startswith("__") and not isinstance(v, types.ModuleType)
                                and k not in KEYED and k not in MAIN_ONLY and k not in RESULTS])
        names, out = s.names_of(m, objs), [s._whole]
        for k in sorted(KEYED):
            v = getattr(cfg, k, None)
            if isinstance(v, dict):
                v = {q: v[q] for q in names if q in v}
            elif isinstance(v, (set, frozenset, list, tuple)):
                v = {q for q in names if q in v}
            out.append((k, stable(v)))
        me, p = objs[0].data, s.g["part"](objs[0])
        if not hasattr(s, "_shape_fns"):
            s._shape_fns = stable(cfg.is_tube), stable(cfg.is_chain)
        h = s.hash_of(me)
        out += [s.ask((s._shape_fns[0], h, p), lambda: bool(cfg.is_tube(p, me))), s.ask((s._shape_fns[1], h, p), lambda: bool(cfg.is_chain(p, me))),
                bool(cfg.is_belt(p)), s.g["mat_rings_for"](p)]
        fm = getattr(cfg, "FORCE_METHOD", {})
        if fm.get(m, fm.get(p)) in getattr(cfg, "BUILDERS", {}):  # a robot's own builder: its whole config file counts
            with open(cfg.__file__, "rb") as f:
                out.append(digest(f.read()))
        return digest(*out)

    def code_key(s):
        if not hasattr(s, "_code"):
            h = [bpy.app.version_string, os.environ.get("SIMPLIFY_CLASSIC", "")]
            for f in CODE:
                p = os.path.join(HERE, f)
                if os.path.exists(p):
                    with open(p, "rb") as fh:
                        h.append(digest(fh.read()))
            s._code = digest(*h)
        return s._code

    def hash_of(s, me):
        if me.name not in s.mh:
            s.mh[me.name] = mesh_hash(me)
        return s.mh[me.name]

    def scene_key(s, objs):
        g, rows = s.g, []
        for o in sorted(objs, key=lambda o: o.name):
            rows.append((o.name, o.data.name, s.hash_of(o.data), np.array(o.matrix_world, np.float32).tobytes().hex(), g["grp"].get(o.name)))
        b = g["build"]
        return digest(rows, round(g["FLOOR_Z"], 7), sorted(b.SEE_THROUGH), sorted(g["CHAIN"]), sorted(g["HEADCYL"]), sorted(g["user_done"]),
                      b.TUBE_MITRED, b.HEX_BODY_FIT)

    # -------------------------------------------------------------- planning
    def split(s, users, is_lib):
        """Who plans which part: this process (-1), a worker, or nobody (cached)."""
        if not s.on:
            return
        me = bpy.data.meshes
        rest = [m for m in users if not is_lib(m)]
        cost = lambda m: tris_of(me[m])
        f = os.path.join(s.dir, "own.json")
        if s.role == "plan":
            s.own = json.load(open(f)) if os.path.exists(f) else shares(rest, cost, s.n)
            return
        if s.cache:
            t0 = time.time()
            scene = s.scene_key(s.g["objs"])
            s.keys = {m: digest("plan", s.code_key(), scene, s.settings_key(m, users[m]), m) for m in rest}
            s.hits = {m: s.index[k] for m, k in s.keys.items() if k in s.index}
            s.g["log"]("cache:", len(s.hits), "of", len(rest), "parts unchanged,", round(time.time() - t0, 1), "s to check")
        if s.procs:
            s.own = shares(rest, cost, s.jobs)
            return
        todo = [m for m in rest if m not in s.hits]
        load = sum(cost(m) + 3000 for m in todo)
        if load <= LIGHT:
            s.own = {m: -1 for m in todo}
        else:
            n = min(s.jobs, len(todo), max(1, int(load / LIGHT * 2)))
            s.own = shares(todo, cost, n)
            json.dump(s.own, open(f, "w"))
            s.start("plan", n, bpy.data.filepath)

    def mine(s, m):
        return not s.on or (m not in s.hits and s.own.get(m, -1) == s.k)

    def planned(s):
        """After the planning loop: a worker hands over and stops; the main process gathers every part."""
        if not s.on:
            return
        plan, stats = s.g["plan"], s.g["stats"]
        if s.role == "plan":
            s.leave({m: (e, ()) for m, e in plan.items() if s.own.get(m) == s.k})
        s.g["prefit_motors"]()  # while the workers are busy
        rec = s.collect("plan") if s.procs else {}
        here = {m: (plan[m], ()) for m in s.own if s.own[m] == -1 and m in plan}
        if here and s.cache:
            s.keep(pack(here, s.path("plan", "main"), "Pplanm"), s.keys)
        s.keep(rec, s.keys)
        for m, (e, _) in unpack({**rec, **s.hits}).items():
            plan[m] = e
            stats[e["method"]] += 1
        missing = set(s.g["users"]) - set(plan)
        if missing:
            raise RuntimeError(f"{len(missing)} parts were not planned: {sorted(missing)[:5]}")
        old = dict(plan)
        plan.clear()
        plan.update({m: old[m] for m in sorted(old)})
        s.g["log"]("parts from workers", len(rec), "from cache", len(s.hits), "here", len(plan) - len(rec) - len(s.hits))

    # -------------------------------------------------------------- simplifying ("decimate" parts)
    def prep_work(s):
        """Worker: simplify its share of the parts in the checkpoint file."""
        with open(os.path.join(s.dir, "mid.pkl"), "rb") as f:
            P = pickle.load(f)
        s.g.update(P["state"])
        plan = s.g["plan"]
        plan.update({m: dec(e, []) for m, e in P["plan"].items() if P["own"][m] == s.k})
        for m, e in plan.items():
            s.g["simplify_part"](m, e)
        s.leave({m: (e, (bpy.data.meshes[m],)) for m, e in plan.items()})

    def near_keys(s, todo):
        g = s.g
        obs = [o for o in g["sc"].objects if o.type == 'MESH' and len(o.data.polygons)]
        lo, hi = [], []
        for o in obs:
            M = np.array(o.matrix_world)
            c = np.array(o.bound_box) @ M[:3, :3].T + M[:3, 3]
            lo.append(c.min(0)); hi.append(c.max(0))
        lo, hi = np.array(lo) - 1e-3, np.array(hi) + 1e-3
        mat = [np.array(o.matrix_world, np.float32).tobytes() for o in obs]
        at = {o.name: i for i, o in enumerate(obs)}
        row = lambda i: (obs[i].name, s.hash_of(obs[i].data), mat[i])
        whole, keys, cfg = None, {}, g["cfg"]
        for m in todo:
            e = g["plan"][m]
            me = bpy.data.meshes[m]
            objs = [bpy.data.objects[n] for n in e["objects"] if n in bpy.data.objects]
            kh = getattr(cfg, "DECIMATE_KEEP_HOLES", False)
            if "plate rebuild rejected" in (e.get("note") or "") or kh:
                if whole is None:
                    whole = digest([row(i) for i in range(len(obs))], round(g["FLOOR_Z"], 7), sorted(g["CHAIN"]), sorted(g["HEADCYL"]))
                near = whole
            else:
                ids = set()
                for o in objs:
                    i = at.get(o.name)
                    if i is not None:
                        ids |= set(np.flatnonzero(((lo <= hi[i]) & (hi >= lo[i])).all(1)).tolist())
                near = digest([row(i) for i in sorted(ids)])
            review = all(any(n in g[k] for k in ("DUP", "HID_A", "HID_B", "BARELY", "REPLACED")) for n in e["objects"])
            keys[m] = digest("prep", s.code_key(), s.hash_of(me), repr(enc(e, [])), near, review,
                             s.settings_key(m, objs) if objs else "", [np.array(o.matrix_world, np.float32).tobytes() for o in objs], m)
        return keys

    def simplify(s):
        """Main: simplify every "decimate" part with the workers, the cache, or here."""
        g = s.g
        plan, log = g["plan"], g["log"]
        todo = [m for m, e in plan.items() if e["method"] == "decimate" and m in bpy.data.meshes]
        if not s.on:
            for m in todo:
                g["simplify_part"](m, plan[m])
            return
        t0 = time.time()
        keys = s.near_keys(todo) if s.cache else {}
        s._prep = keys
        hits = {m: s.index[k] for m, k in keys.items() if k in s.index}
        rest = [m for m in todo if m not in hits]
        cost = lambda m: tris_of(bpy.data.meshes[m])
        load, rec, here = sum(cost(m) + 3000 for m in rest), {}, []
        if rest and load <= LIGHT:
            here = rest
            for m in rest:
                g["simplify_part"](m, plan[m])
            if s.cache:
                s.keep(pack({m: (plan[m], (bpy.data.meshes[m],)) for m in rest}, s.path("prep", "main"), "Pprepm"), keys)
        elif rest:
            n = min(s.jobs, len(rest), max(1, int(load / LIGHT * 2)))
            own = shares(rest, cost, n)
            keep = [m for m in rest if not bpy.data.meshes[m].use_fake_user]  # meshes without users are not saved
            for m in keep:
                bpy.data.meshes[m].use_fake_user = True
            mid = os.path.join(s.dir, "mid.blend")
            bpy.ops.wm.save_as_mainfile(filepath=mid, copy=True, compress=False)
            for m in keep:
                bpy.data.meshes[m].use_fake_user = False
            with open(os.path.join(s.dir, "mid.pkl"), "wb") as f:
                pickle.dump({"own": own, "plan": {m: enc(plan[m], []) for m in rest}, "state": {k: g[k] for k in STATE}}, f)
            s.start("prep", n, mid)
            rec = s.collect("prep")
            s.keep(rec, keys)
            os.remove(mid)
        new = unpack({**rec, **hits})
        if set(new) | set(here) != set(todo):
            raise RuntimeError("a part is missing from the workers' results")
        for m in todo:
            if m in here:
                continue
            e, (me,) = new[m]
            old = bpy.data.meshes[m]
            old.user_remap(me)
            bpy.data.meshes.remove(old)
            me.name = m
            plan[m].clear()
            plan[m].update(e)
            if e["method"] == "decimate":
                for on in e["objects"]:
                    o = bpy.data.objects.get(on)
                    if o:
                        g["add_decimate"](o, e["ratio"])
        drop_copies()
        log("simplified", len(todo), "parts:", len(rec), "by workers,", len(hits), "from cache,", len(here), "here,", round(time.time() - t0, 1), "s")
        s.save_index()

    # -------------------------------------------------------------- cache files
    def keep(s, rec, keys):
        """Put finished parts into the cache folder."""
        if not s.cache or not rec:
            return
        moved = {}
        for m, r in rec.items():
            f = r["file"]
            if f and f not in moved:
                moved[f] = os.path.join(s.cache, "parts", f"{s.stamp}_{os.path.basename(f)}")
                try:
                    os.link(f, moved[f])
                except OSError:
                    shutil.copy2(f, moved[f])
            if m in keys:
                s.index[keys[m]] = dict(r, file=moved.get(f))

    def save_index(s):
        if not s.cache:
            return
        try:
            with open(os.path.join(s.cache, "runs.json")) as f:
                runs = json.load(f)
        except (OSError, ValueError):
            runs = []
        runs = (runs + [s.stamp])[-KEEP_RUNS:]
        used = set(s.used_keys())
        for k in used:
            s.index[k]["used"] = s.stamp
        s.index = {k: r for k, r in s.index.items() if r.get("used", s.stamp) in runs}
        tmp = os.path.join(s.cache, f"index.pkl.{os.getpid()}")
        with open(tmp, "wb") as f:
            pickle.dump(s.index, f)
        os.replace(tmp, os.path.join(s.cache, "index.pkl"))
        with open(tmp, "wb") as f:
            pickle.dump(s.answers, f)
        os.replace(tmp, os.path.join(s.cache, "answers.pkl"))
        with open(os.path.join(s.cache, "runs.json"), "w") as f:
            json.dump(runs, f)
        live = {os.path.basename(r["file"]) for r in s.index.values() if r["file"]}
        for f in os.listdir(os.path.join(s.cache, "parts")):  # files of runs nobody uses any more
            if f not in live:
                os.remove(os.path.join(s.cache, "parts", f))

    def used_keys(s):
        return [k for k in list(s.keys.values()) + list(getattr(s, "_prep", {}).values()) if k in s.index]
