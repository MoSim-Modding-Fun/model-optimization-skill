#!/usr/bin/env python3
# Runs the slow steps of a robot over several Blenders, sized to the memory that is free now. Plain python3; it puts
# itself under the guard (lock + memory cap), so call it directly, never through guard.sh / bl.sh:
#   python3 run.py vis      <work dir>            visibility pass -> vis.json
#   python3 run.py before   <work dir>            the CAD's own "before" renders (once per source) -> qa_before/
#   python3 run.py pipeline <work dir> <run>      pipeline -> implode -> phase3 -> colours -> <run>/ready.blend, run.done
#   python3 run.py colour   <work dir> <run>      only the colours again, after a change in colours.json (~10 s)
#   python3 run.py qa       <work dir> <run>      assemble.py / patch.py (if the robot has them), then every check
#   python3 run.py shots    <work dir> <run> <final dir>    the per-object before / after images
#   python3 run.py cleanup  "<dir>/<name>.blend"  phase 1 for very large CADs (cleanup/run_phase1.py) with several batches at once
# Several steps in one guarded call: python3 run.py pipeline+qa <work dir> <run>
# Options: --robot NAME (or ROBOT=NAME)   --no-cache (redo every part)   --jobs N   --max-gb 16 (config "max_job_gb")
#          --classic (old single-process code, to compare)   --plan (print the size it would use, start nothing)
#
# Memory: one worker's need is taken from the last run of that step on this robot (cache/mem.json), else from the size
# of the file; the job asks for what is free minus the share the guard keeps free (MIN_FREE, 15 %), at most --max-gb, and
# starts as many workers as fit. It never waits for memory it can do without: with little free it runs fewer workers, down
# to one process; the guard waits only when even that one does not fit.
# Robot-specific steps are picked up from the work dir when they exist: post.py (blender script: in = phase3.blend, args
# -- <out.blend>), colours.json (colour.py), assemble.py, patch.py, and steps.json for toolkit steps between the pipeline
# and implode.py, in order: [["module_fit.py", "place", "{W}/frames.json", "{out}", "{O}/modules.json"],
# ["chain_join.py", "{W}/runs.json", "{out}", "{W}/chain_cad.blend"]] (each opens the file the one before it wrote).
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import paths  # noqa: E402
import sysmem  # noqa: E402

GB = 2 ** 30
CORES = os.cpu_count() or 8
T0 = time.time()


def say(*a):
    print(f"[{time.time() - T0:6.1f}s]", *a, flush=True)


def fail(msg):
    say("FAILED:", msg)
    sys.exit(1)


# ------------------------------------------------------------------ size
def memfile(work):
    return os.path.join(work, "cache", "mem.json")


def learned(work):
    try:
        with open(memfile(work)) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def learn(work, step, logs):
    """Remember the highest worker peak (the "peak ... MB" line of its log)."""
    peak = 0
    for p in logs:
        try:
            with open(p, encoding="utf-8", errors="replace") as f:
                peak = max([peak] + [int(x) for x in re.findall(r"peak (\d+) MB", f.read())])
        except OSError:
            pass
    if peak:
        d = learned(work)
        d[step] = peak
        os.makedirs(os.path.dirname(memfile(work)), exist_ok=True)
        with open(memfile(work), "w") as f:
            json.dump(d, f, indent=1)


def size(work, step, blend, most, a):
    """(workers, cap in GB) for this step with the memory that is free now."""
    m = sysmem.mem()
    keep = max(15.0, float(os.environ.get("MIN_FREE", "15"))) / 100  # the guard's start gate: it waits for this much left over
    free = m["available"] / GB - keep * m["total"] / GB - 0.4
    if m["commit_limit"]:
        free = min(free, 0.95 * (m["commit_limit"] - m["commit_used"]) / GB)
    top = min(free, a.max_gb)
    est = learned(work).get(step)
    # first run: 0.7 GB for Blender itself plus 8 times the file (compressed CAD); measured 1.6 GB for a 160 MB file
    per = est / 1024 * 1.15 if est else 0.7 + 8.0 * os.path.getsize(blend) / GB
    lead = 1.8 * per if step in ("plan", "pipeline") else 0.0  # the main process also holds the swapped scene
    n = int((top - lead) / per)
    n = max(0, min(n, most, a.jobs or most))
    one = min(a.max_gb, (lead or per) * 1.1 + 0.5)  # what one process needs: with less free the guard waits, instead of a job dying at its cap
    return n, round(max(2.0, one, min(top, lead + max(n, 1) * per * 1.1 + 0.5)), 1), round(per, 2)


# ------------------------------------------------------------------ processes
def bl(blend, script, args, log, threads=2, env=None, code=True):
    cmd = [paths.blender(), "-b", "--factory-startup", "-t", str(threads)] + ([blend] if blend else [])
    cmd += (["--python-exit-code", "9"] if code else []) + ["--python", script, "--"] + [str(x) for x in args]
    os.makedirs(os.path.dirname(log), exist_ok=True)
    return subprocess.Popen(cmd, env=dict(os.environ, **(env or {})), stdout=open(log, "w"), stderr=subprocess.STDOUT)


def tk(name):
    return os.path.join(HERE, name)


def colour(blend, args, log, lacks=True):
    """colour.py saves its file and ends with 3 when it has something for you to look at: the run goes on, loudly."""
    r = bl(blend, tk("colour.py"), args, log, threads=8).wait()
    with open(log, encoding="utf-8", errors="replace") as f:
        rows = [x.strip() for x in f if x.startswith("COLOUR") and ("PROBLEM" in x or (lacks and "LACKS" in x))]
    if r not in (0, 3):
        fail(f"colour.py exit {r}, see {log}")
    say("colour.py done", "" if not r else f"WITH {sum('PROBLEM' in x for x in rows)} PROBLEMS, see {log}")
    for x in rows[:12]:
        say("  ", x[:200])


def step(blend, script, args, log, **k):
    t = time.time()
    r = bl(blend, script, args, log, **k).wait()
    if r:
        fail(f"{os.path.basename(script)} exit {r}, see {log}")
    say(os.path.basename(script), "done in", round(time.time() - t, 1), "s")


def many(procs, what):
    """Wait for [(name, process, log)]; stop the others and give up if one fails."""
    t, left = time.time(), list(procs)
    while left:
        for q in list(left):
            r = q[1].poll()
            if r is None:
                continue
            left.remove(q)
            if r:
                for o in left:
                    o[1].kill()
                fail(f"{what}: {q[0]} exit {r}, see {q[2]}")
        time.sleep(0.2)
    say(what, "done in", round(time.time() - t, 1), "s,", len(procs), "processes")


def shards(n, blend, script, args, logbase, what, env=None, threads=2):
    q = []
    for k in range(n):
        log = f"{logbase}.{k}.log"
        q.append((f"part {k}", bl(blend, script, args, log, threads=threads, env=dict(env or {}, SIMPLIFY_SHARD=f"{k}/{n}")), log))
    many(q, what)


# ------------------------------------------------------------------ steps
def do_vis(a, w, n):
    n, out = max(n, 1), os.path.join(w, "vis.json")
    shards(n, os.path.join(w, "exploded.blend"), tk("vis.py"), [out, a.views, a.px], os.path.join(w, "logs", "vis"), "visibility")
    if n > 1:
        parts = [json.load(open(f"{out}.{k}")) for k in range(n)]
        res = {"groups": parts[0]["groups"], "passes": {}}
        for g in ["full"] + list(parts[0]["groups"]):
            got = [p["passes"][g] for p in parts if g in p["passes"]]
            px = {}
            for q in got:
                for o, (mx, sm, nv) in q["px"].items():
                    r = px.setdefault(o, [0, 0, 0])
                    px[o] = [max(r[0], mx), r[1] + sm, r[2] + nv]
            res["passes"][g] = {"px": px, "mm_per_px": got[0]["mm_per_px"]}
        for g in parts[0]["see"]:
            res["passes"]["full"]["px"].update(res["passes"][g]["px"])
        with open(out + ".tmp", "w") as f:
            json.dump(res, f)
        os.replace(out + ".tmp", out)
        for k in range(n):
            os.remove(f"{out}.{k}")
    for f in os.listdir(w):
        if f.startswith("vis.json.") and f.endswith(".tmp.png"):
            os.remove(os.path.join(w, f))


def do_before(a, w, n):
    n, q, ex = max(n, 1), os.path.join(w, "qa_before"), os.path.join(w, "exploded.blend")
    os.makedirs(os.path.join(q, "pairs"), exist_ok=True)
    env = {"CULL": os.environ.get("CULL", "")}
    p = bl(ex, tk("compare.py"), [os.path.join(w, "cmp", "before"), 0, "clean"], os.path.join(q, "cmp.log"), threads=3)
    shards(n, ex, tk("render_pairs.py"), ["before", os.path.join(q, "pairs.json"), os.path.join(q, "pairs")], os.path.join(q, "before"),
           "before renders", env)
    many([("compare", p, os.path.join(q, "cmp.log"))], "whole-robot views")


def do_colour(a, w, n):
    """The colours of a run, from its uncoloured files: also on its own, after colours.json changed (an answer, a photo)."""
    o = os.path.join(w, a.run)
    F = lambda f: os.path.join(o, f)
    last = F("post.blend") if os.path.exists(F("post.blend")) else F("phase3.blend")
    done = sorted((f for f in os.listdir(o) if re.fullmatch(r"step\d+\.blend", f)), key=lambda f: int(f[4:-6]))
    pieces = F(done[-1] if done else "simplified_exploded.blend")
    cj = os.path.join(w, "colours.json")
    if os.path.exists(cj):
        colour(last, ["apply", cj, F("coloured.blend"), F("colours.report.json")], F("colour.log"))
        # the exploded copy too: the per-part sheets are rendered from it
        colour(pieces, ["apply", cj, F("coloured_exploded.blend"), F("colours_exploded.report.json")], F("colour_exploded.log"), lacks=False)
        last = F("coloured.blend")
    else:
        say("no colours.json: this run keeps the CAD's colours (colour.py draft makes a first list)")
    shutil.copy2(last, F("ready.blend"))


def do_pipeline(a, w, n):
    o = os.path.join(w, a.run)
    if os.path.exists(os.path.join(o, "run.done")) and not a.force:
        fail(f"{o} already holds a finished run; pick another run name (or --force)")
    if os.path.isdir(o) and os.listdir(o) and not os.path.exists(os.path.join(o, "pipeline.log")):
        fail(f"{o} is not a run folder and would be deleted; pick another run name")
    shutil.rmtree(o, ignore_errors=True)
    os.makedirs(o)
    env = {}
    if a.classic:
        env["SIMPLIFY_CLASSIC"] = "1"
    elif n:
        th = max(1, min(3, CORES // (n + 1)))
        env = {"SIMPLIFY_JOBS": f"{n}:{th}", "SIMPLIFY_PLAN_DIR": os.path.join(o, "plan"), "OPENBLAS_NUM_THREADS": str(th),
               "OMP_NUM_THREADS": str(th)}
    if not a.classic and not a.no_cache:
        env["SIMPLIFY_CACHE"] = os.path.join(w, "cache")
    out = os.path.join(o, "simplified_exploded.blend")
    step(os.path.join(w, "exploded.blend"), tk("pipeline.py"), [os.path.join(w, "vis.json"), out, os.path.join(o, "report.json")],
         os.path.join(o, "pipeline.log"), threads=8, env=env)
    if n and not a.classic:
        learn(w, "pipeline", [os.path.join(o, "plan", f) for f in os.listdir(os.path.join(o, "plan")) if f.endswith(".log")])
        shutil.rmtree(os.path.join(o, "plan", "tmp"), ignore_errors=True)
        for f in os.listdir(os.path.join(o, "plan")):  # finished parts are in the cache; keep the logs
            if f.endswith((".blend", ".pkl")):
                os.remove(os.path.join(o, "plan", f))
    if not os.path.exists(out):
        fail("the pipeline wrote no file, see pipeline.log")
    sj = os.path.join(w, "steps.json")
    if os.path.exists(sj):  # library modules placed, chain links joined
        with open(sj, encoding="utf-8") as f:
            rows = json.load(f)
        for i, (name, *args) in enumerate(rows):
            nxt = os.path.join(o, f"step{i + 1}.blend")
            step(out, tk(name) if os.path.exists(tk(name)) else os.path.join(w, name),
                 [x.replace("{W}", w).replace("{O}", o).replace("{out}", nxt) for x in args],
                 os.path.join(o, name.replace(".py", f"{i + 1}.log")), threads=8)
            out = nxt
    step(out, tk("implode.py"), [os.path.join(o, "imploded.blend")], os.path.join(o, "implode.log"), threads=8)
    step(os.path.join(o, "imploded.blend"), tk("phase3.py"), [os.path.join(o, "phase3.blend"), os.path.join(o, "phase3.json"), "--cad-mats",
         os.path.join(w, "cad_mats.json")], os.path.join(o, "phase3.log"), threads=8)
    if os.path.exists(os.path.join(w, "post.py")):
        step(os.path.join(o, "phase3.blend"), os.path.join(w, "post.py"), [os.path.join(o, "post.blend")], os.path.join(o, "post.log"), threads=8)
    do_colour(a, w, n)
    with open(os.path.join(o, "run.done"), "w") as f:
        f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {time.time() - T0:.0f} s, {n} workers\n")


def do_qa(a, w, n):
    n, o = max(n, 1), os.path.join(w, a.run)
    F, L = os.path.join(o, "final.blend"), lambda f: os.path.join(o, f)
    if os.path.exists(L("qa.done")):
        os.remove(L("qa.done"))
    src = L("ready.blend") if os.path.exists(L("ready.blend")) else L("phase3.blend")
    steps = sorted((f for f in os.listdir(o) if re.fullmatch(r"step\d+\.blend", f)), key=lambda f: int(f[4:-6]))
    pcs = L("coloured_exploded.blend") if os.path.exists(L("coloured_exploded.blend")) else L(steps[-1] if steps else "simplified_exploded.blend")
    pc = L("pc_patched.blend")
    if not os.path.exists(L("report_pipeline.json")):
        shutil.copy2(L("report.json"), L("report_pipeline.json"))
    rs = bl(pcs, tk("review_sync.py"), [L("report_pipeline.json"), L("report.json")], L("review_sync.log"))
    if os.path.exists(os.path.join(w, "assemble.py")):
        step(src, os.path.join(w, "assemble.py"), [F], L("assemble.log"), threads=6, code=False)
    else:
        shutil.copy2(src, F)
    shutil.copy2(pcs, pc)
    if os.path.exists(os.path.join(w, "patch.py")):
        for f, lg in ((F, "patch.log"), (pc, "patch_pc.log")):
            step(f, os.path.join(w, "patch.py"), [], L(lg), threads=6)
    many([("review_sync", rs, L("review_sync.log"))], "review sync")
    b = os.path.join(w, "qa_before")
    os.makedirs(L("pairs"), exist_ok=True)
    if not os.path.exists(os.path.join(b, "pairs.json")):
        fail("no before renders: run.py before <work dir> first")
    shutil.copy2(os.path.join(b, "pairs.json"), L("pairs.json"))
    for f in os.listdir(os.path.join(b, "pairs")):
        shutil.copy2(os.path.join(b, "pairs", f), L("pairs"))
    # checks that don't draw run beside the renders, two at a time
    checks = [("verify.py", [os.path.join(w, "orig_names.json"), L("verify.fbx")], "verify.log"),
              ("tfcheck.py", ["check", os.path.join(w, "tf_src.json"), os.path.join(w, "orig_names.json")], "tfcheck.log"),
              ("report.py", [L("report.json"), L("report.csv"), L("totals.json")], "report.log"),
              ("zfight.py", [L("zf.json"), 200], "zf.log"),
              ("hexcheck.py", [os.path.join(w, "exploded.blend"), L("hexcheck.json")], "hexcheck.log"),
              ("flip_backfacing.py", ["-", "@lib"], "flipbf.log"),
              ("compare.py", [os.path.join(w, "cmp", a.run), 1], "cmp.log")]
    r = max(1, min(4, n - 2))
    ren = [(f"renders {k}", bl(pc, tk("render_pairs.py"), ["after", L("pairs.json"), L("pairs")], L(f"after.{k}.log"),
                              env={"CULL": "1", "SIMPLIFY_SHARD": f"{k}/{r}"}), L(f"after.{k}.log")) for k in range(r)]
    t, live, todo, bad, sheets = time.time(), [], list(checks), [], None
    while todo or live or ren or (sheets and sheets.poll() is None):
        for q in list(ren):
            if q[1].poll() is not None:
                ren.remove(q)
                if q[1].returncode:
                    fail(f"{q[0]}, see {q[2]}")
        if not ren and sheets is None:
            if r > 1:
                part = [json.load(open(L(f"pairs.{k}.json"))) for k in range(r)]
                with open(L("pairs.json"), "w") as f:
                    json.dump([part[i % r][i] for i in range(len(part[0]))], f)
                for k in range(r):
                    os.remove(L(f"pairs.{k}.json"))
            say("after renders done in", round(time.time() - t, 1), "s")
            sheets = subprocess.Popen([sys.executable, tk("make_sheets.py"), o], stdout=open(L("sheets.log"), "w"), stderr=subprocess.STDOUT)
        for q in list(live):
            if q[1].poll() is not None:
                live.remove(q)
                say(q[0], "done", "" if not q[1].returncode else f"EXIT {q[1].returncode}, see {q[2]}")
                if q[1].returncode:
                    bad.append(q[0])
        while todo and len(live) < max(1, n - len(ren)):
            s, args, lg = todo.pop(0)
            live.append((s, bl(F, tk(s), args, L(lg), code=s != "zfight.py"), L(lg)))
        time.sleep(0.2)
    if sheets.returncode:
        bad.append("make_sheets.py")
    if os.path.exists(L("zf_cad.json")):
        os.remove(L("zf_cad.json"))
    if os.path.exists(L("zf.json")):  # the same pairs in the CAD: what overlaps there too is not the simplification's
        bl(os.path.join(w, "exploded.blend"), tk("zfight.py"), [L("zf_cad.json"), 200], L("zf_cad.log"), env={"ZF_RUN": L("zf.json")}, code=False).wait()
    if os.path.exists(L("zf_cad.json")):
        with open(L("zf_cad.log"), encoding="utf-8", errors="replace") as f:
            say("z-fights the CAD does not have:", sum(x.startswith("ZF new") for x in f), "pairs, see", L("zf_cad.log"))
    else:
        bad.append("zfight.py on the CAD")
    if bad:
        fail("checks that did not finish: " + ", ".join(bad))
    with open(L("qa.done"), "w") as f:
        f.write(time.strftime("%Y-%m-%d %H:%M:%S") + "\n")


def do_shots(a, w, n):
    n, o, out = max(n, 1), os.path.join(w, a.run), os.path.join(w, "objshots")
    os.makedirs(out, exist_ok=True)
    pc = os.path.join(o, "pc_patched.blend")
    ex = os.path.join(w, "exploded.blend")
    t, q = time.time(), []
    shards(n, ex, tk("object_shots.py"), ["before", o, out, a.shot_px], os.path.join(out, "before"), "CAD pictures")
    shards(n, pc, tk("object_shots.py"), ["after", o, out], os.path.join(out, "after"), "simplified pictures")
    if n > 1:
        for nm in ("shots", "meta"):
            rows = sorted((x for k in range(n) for x in json.load(open(os.path.join(out, f"{nm}.{k}.json")))), key=lambda x: x["i"])
            with open(os.path.join(out, nm + ".json"), "w") as f:
                json.dump(rows, f, indent=1)
            for k in range(n):
                os.remove(os.path.join(out, f"{nm}.{k}.json"))
    r = subprocess.run([sys.executable, tk("object_compose.py"), out, a.extra, str(max(4, CORES - 4))],
                       stdout=open(os.path.join(out, "compose.log"), "w"), stderr=subprocess.STDOUT).returncode
    if r:
        fail(f"object_compose.py exit {r}, see {out}/compose.log")
    say("per-object images done in", round(time.time() - t, 1), "s")


def do_cleanup(a, w, n):
    r = subprocess.run([sys.executable, tk(os.path.join("cleanup", "run_phase1.py")), a.work, "--jobs", str(max(n, 1)), "--cap", str(a.cap), "--alone", str(a.cap // 2)]).returncode
    if r:
        fail(f"run_phase1.py exit {r}")


STEPS = {"vis": (do_vis, 4), "before": (do_before, 5), "pipeline": (do_pipeline, 9), "colour": (do_colour, 0), "qa": (do_qa, 7), "shots": (do_shots, 7),
         "cleanup": (do_cleanup, 6)}


def main():
    ap = argparse.ArgumentParser(description="run.py: see the header of this file")
    ap.add_argument("steps"); ap.add_argument("work"); ap.add_argument("run", nargs="?"); ap.add_argument("extra", nargs="?")
    ap.add_argument("--robot", default=os.environ.get("ROBOT")); ap.add_argument("--jobs", type=int, default=0)
    ap.add_argument("--max-gb", type=float, default=float(paths.config().get("max_job_gb", 16)))
    ap.add_argument("--views", type=int, default=80); ap.add_argument("--px", type=int, default=1400); ap.add_argument("--shot-px", type=int, default=1600)
    ap.add_argument("--cap", type=int, default=1_000_000, help="cleanup: unique tris per batch")
    for f in ("--no-cache", "--classic", "--plan", "--force"):
        ap.add_argument(f, action="store_true")
    a = ap.parse_args()
    steps = a.steps.split("+")
    for s in steps:
        if s not in STEPS:
            ap.error(f"unknown step {s}; one of {', '.join(STEPS)}")
        if s in ("pipeline", "colour", "qa", "shots") and not a.run:
            ap.error(f"{s} needs a run name")
        if a.run and not re.fullmatch(r"[\w-][\w.-]*", a.run):
            ap.error(f"{a.run!r} is not a run name: one folder name inside the work dir, no path")
        if s == "shots" and not a.extra:
            ap.error("shots needs the folder for the finished images")
    if steps != ["cleanup"] and not a.robot:
        ap.error("--robot NAME (or ROBOT=NAME) is needed")
    a.work = os.path.abspath(a.work)
    w = a.work if os.path.isdir(a.work) else os.path.join(os.path.dirname(a.work), "_work")
    blend = os.path.join(w, "exploded.blend") if os.path.isdir(a.work) else a.work
    if not os.path.exists(blend):
        fail(f"{blend} not found (prep.py makes it)")
    if "SIMPLIFY_INNER" not in os.environ:
        plan = {s: size(w, s, blend, STEPS[s][1], a) for s in steps}
        cap = max(p[1] for p in plan.values())
        say("plan:", {s: f"{p[0]} workers of {p[2]} GB" for s, p in plan.items()}, "cap", cap, "GB, free now",
            round(sysmem.mem()["available"] / GB, 1), "GB")
        if a.plan:
            return
        env = dict(os.environ, SIMPLIFY_INNER=json.dumps({s: p[0] for s, p in plan.items()}), ROBOT=a.robot or "")
        guard = os.path.join(os.path.dirname(HERE), "scripts", "guard.py")
        sys.exit(subprocess.run([sys.executable, guard, "--lock", "--mem", f"{cap}G", "--cpu", f"{CORES * 100}%", "--", sys.executable,
                                 os.path.abspath(__file__)] + sys.argv[1:], env=env).returncode)
    inner, times = json.loads(os.environ["SIMPLIFY_INNER"]), {}
    for s in steps:
        t = time.time()
        STEPS[s][0](a, w, inner[s])
        times[s] = round(time.time() - t, 1)
    say("TIMES", times)


if __name__ == "__main__":
    main()
