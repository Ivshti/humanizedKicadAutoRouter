#!/usr/bin/env python3
"""Benchmark humanRouter on a set of boards, judged by KiCad's DRC.

    python3 bench/bench.py BOARDS.json OUTDIR [--ref GITREF] [--minutes 6] [--boards A,B]
                           [--args "--portfolio 2"] [--other NAME='CMD {in} {out}'] [--mem-mb 8192]

BOARDS.json: [{"name", "pcbench": "<PCBench dir>"} | {"name", "src": "path.kicad_pcb", "rip": true}]
(a board may add "args": run.py options for that board, e.g. "--keep-copper")
(bench/boards/*.json; bench/fetch_pcbench.sh fetches the PCBench boards). Every board is resaved
once by KiCad's pcbnew (--rip: tracks, vias and outer zones removed) so each router gets the
same input. --ref benches a frozen export of that commit instead of this checkout. --other
adds another router: CMD routes {in} into {out} (a .kicad_pcb path), timed and judged alike.
Each job runs under a memory watchdog (--mem-mb, resident set of its process group).

Writes OUTDIR/results.jsonl (one line per board and router) and prints a summary;
bench/compare.py puts runs side by side.
"""
import argparse
import json
import os
import pathlib
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
from judge import judge, runDrc  # noqa: E402
from style import style  # noqa: E402

KPY = os.environ.get("KPY", "/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/"
                            "Versions/Current/bin/python3")
PCBENCH = HERE / "data/freerouting/scripts/benchmark/fixtures/PCBench"
FR_RESULTS = HERE / "data/freerouting/scripts/benchmark/results/benchmarks.json"


def groupRssMb(pgid):
    out = subprocess.run(["ps", "-A", "-o", "pgid=,rss="], capture_output=True, text=True).stdout
    return sum(int(r) for g, r in (line.split() for line in out.splitlines() if len(line.split()) == 2)
               if g == str(pgid)) / 1024


def runJob(cmd, log, timeout, memMb):
    """Runs a shell command in its own process group, killed past memMb resident or timeout.
    Returns (exit code, wall s, peak MB, why killed or None)."""
    t0, peak, why = time.time(), 0.0, None
    with open(log, "a") as f:
        f.write(f"$ {cmd}\n")
        f.flush()
        p = subprocess.Popen(["/bin/bash", "-c", cmd], stdout=f, stderr=subprocess.STDOUT,
                             start_new_session=True)
        while p.poll() is None:
            peak = max(peak, groupRssMb(p.pid))
            if peak > memMb:
                why = f"memory ({peak:.0f} MB)"
            elif time.time() - t0 > timeout:
                why = f"timeout ({timeout:.0f} s)"
            if why:
                os.killpg(p.pid, signal.SIGKILL)
                p.wait()
                f.write(f"\nbench: killed, {why}\n")
                break
            time.sleep(1.0)
    return p.returncode, time.time() - t0, peak, why


def prepare(board, bd):
    """The shared input: bd/input.kicad_pcb (+ .kicad_pro/.kicad_dru), and its DRC."""
    inp = bd / "input.kicad_pcb"
    if not inp.exists():
        src = pathlib.Path(board["src"]) if "src" in board else PCBENCH / board["pcbench"] / "unrouted.kicad_pcb"
        if not src.exists():
            raise FileNotFoundError(f"{board['name']}: {src} not found (run bench/fetch_pcbench.sh?)")
        bd.mkdir(parents=True, exist_ok=True)
        p = subprocess.run([KPY, str(HERE / "prep.py"), str(src), str(inp)] + (["--rip"] if board.get("rip") else []),
                           capture_output=True, text=True)
        if not inp.exists():
            raise RuntimeError(f"{board['name']}: pcbnew could not resave {src}: {p.stderr[-400:]}")
        # the project and rules as the source has them: pcbnew writes no project file when
        # another process holds the source project's lock (runs prepared in parallel)
        for ext in (".kicad_pro", ".kicad_dru"):
            s = src.with_suffix(ext)
            if s.exists() and not (bd / f"input{ext}").exists():
                shutil.copy(s, bd / f"input{ext}")
    report = bd / "input.drc.json"
    return inp, (json.loads(report.read_text()) if report.exists() else runDrc(inp, report))


def placeRules(dst, inp):
    """The input's rules next to a routed board, so DRC judges it by them (a router may
    rewrite its own copy)."""
    for ext in (".kicad_pro", ".kicad_dru"):
        s = inp.with_suffix(ext)
        if s.exists():
            shutil.copy(s, dst.with_suffix(ext))


def freeroutingResults():
    """{board: {clean, unrouted, violations}} from Freerouting's own published runs (latest)."""
    if not FR_RESULTS.exists():
        return {}
    out = {}
    for r in json.loads(FR_RESULTS.read_text())["runs"]:
        fx = r.get("fixture", {})
        if fx.get("group") != "PCBench":
            continue
        q = r.get("quality", {})
        name = fx["relative_path"].split("/")[1]
        out[name] = dict(tier=fx.get("tier"), unrouted=q.get("unrouted_connections"),
                         violations=q.get("clearance_violations"),
                         clean=q.get("unrouted_connections") == 0 and q.get("clearance_violations") == 0)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("boards")
    ap.add_argument("outdir")
    ap.add_argument("--ref", help="bench this git commit/branch (exported) instead of the checkout")
    ap.add_argument("--minutes", type=float, default=6.0)
    ap.add_argument("--boards", dest="only", help="comma-separated board names")
    ap.add_argument("--args", default="", help="extra run.py arguments")
    ap.add_argument("--other", action="append", default=[], metavar="NAME=CMD",
                    help="another router: CMD with {in} and {out} placeholders")
    ap.add_argument("--no-hr", action="store_true", help="only the --other routers")
    ap.add_argument("--mem-mb", type=float, default=8192)
    a = ap.parse_args()
    out = pathlib.Path(a.outdir).resolve()
    out.mkdir(parents=True, exist_ok=True)
    boards = json.loads(pathlib.Path(a.boards).read_text())
    if a.only:
        keep = set(a.only.split(","))
        boards = [b for b in boards if b["name"] in keep]
    code = REPO
    commit = subprocess.run(["git", "-C", str(REPO), "rev-parse", "--short", a.ref or "HEAD"],
                            capture_output=True, text=True).stdout.strip()
    if a.ref:
        code = out / "code"
        if code.exists():
            shutil.rmtree(code)
        code.mkdir()
        tar = subprocess.run(["git", "-C", str(REPO), "archive", a.ref], capture_output=True, check=True).stdout
        subprocess.run(["tar", "-x", "-C", str(code)], input=tar, check=True)
    elif subprocess.run(["git", "-C", str(REPO), "status", "--porcelain", "--untracked-files=no"],
                        capture_output=True, text=True).stdout.strip():
        commit += "+dirty"
    routers = [] if a.no_hr else [("hr", f"'{KPY}' '{code / 'run.py'}' {{in}} --out {{dir}} "
                                         f"--minutes {a.minutes:g} {a.args}")]
    for o in a.other:
        name, cmd = o.split("=", 1)
        routers.append((name, cmd))
    (out / "meta.json").write_text(json.dumps(dict(commit=commit, minutes=a.minutes, args=a.args,
                                                   routers=[r for r, _ in routers], started=time.ctime()), indent=1))
    fr = freeroutingResults()
    for b in boards:
        bd = out / b["name"]
        try:
            inp, before = prepare(b, bd)
        except (FileNotFoundError, RuntimeError) as e:
            print(f"{b['name']}: skipped: {e}", flush=True)
            continue
        for name, cmd in routers:
            d = bd / name
            if d.exists():
                shutil.rmtree(d)
            d.mkdir()
            routed = d / ("input.kicad_pcb" if name == "hr" else "out.kicad_pcb")
            full = cmd.format(**{"in": shlex.quote(str(inp)), "out": shlex.quote(str(routed)),
                                 "dir": shlex.quote(str(d))})
            if name == "hr" and b.get("args"):
                full += " " + b["args"]
            print(f"[{time.strftime('%H:%M:%S')}] {b['name']} / {name} ...", flush=True)
            rc, wall, peak, killed = runJob(full, d / "log.txt", a.minutes * 60 * 3 + 600, a.mem_mb)
            res = dict(board=b["name"], router=name, commit=commit if name == "hr" else None,
                       exit=rc, wall_s=round(wall, 1), peak_mb=round(peak), killed=killed,
                       output=routed.exists())
            if routed.exists():
                placeRules(routed, inp)
                res.update(judge(before, runDrc(routed, d / "drc.json")))
                res["unconnected_before"] = len(before.get("unconnected_items", []))
                res["style"] = style(routed)
            if b.get("pcbench") in fr:
                res["freerouting"] = fr[b["pcbench"]]
            with open(out / "results.jsonl", "a") as f:
                f.write(json.dumps(res) + "\n")
            print(f"   -> {'CLEAN' if res.get('clean') else 'open'} {res.get('unconnected', '-')} unconnected, "
                  f"added {res.get('added', '-')}, {wall:.0f} s, {peak:.0f} MB"
                  + (f", killed: {killed}" if killed else ""), flush=True)


if __name__ == "__main__":
    main()
