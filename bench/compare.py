#!/usr/bin/env python3
"""Runs side by side: python3 bench/compare.py RUNDIR[:ROUTER] [RUNDIR[:ROUTER] ...] [--md]

Each column is one router of one run (default hr). Cells: CLEAN or open, unconnected items,
added DRC errors, signal vias (nets with no zone), wall time. A last column gives Freerouting's own published result on the
PCBench boards (when the run has it). --md prints a Markdown table.
"""
import json
import pathlib
import sys

md = "--md" in sys.argv
cols = []
for spec in [a for a in sys.argv[1:] if a != "--md"]:
    d, _, router = spec.partition(":")
    router = router or "hr"
    rows = {}
    for line in open(pathlib.Path(d) / "results.jsonl"):
        r = json.loads(line)
        if r["router"] == router:
            rows[r["board"]] = r
    meta = pathlib.Path(d) / "meta.json"
    label = pathlib.Path(d).name + ("" if router == "hr" else f":{router}")
    if meta.exists() and router == "hr":
        label += f" ({json.loads(meta.read_text())['commit']})"
    cols.append((label, rows))
boards = list(dict.fromkeys(b for _, rows in cols for b in rows))


def cell(r):
    if r is None:
        return "-"
    if "unconnected" not in r:
        return "FAIL" + (f" ({r['killed']})" if r.get("killed") else f" (exit {r['exit']})")
    added = sum(r.get("added", {}).values())
    v = r.get("style", {}).get("signalVias")
    return (f"{'CLEAN' if r['clean'] else 'open'} {r['unconnected']}u {added}e"
            + (f" {v}v" if v is not None else "") + f" {r['wall_s']:.0f}s")


def fr(b):
    for _, rows in cols:
        f = rows.get(b, {}).get("freerouting")
        if f:
            return f"{'CLEAN' if f['clean'] else 'open'} {f['unrouted']}u {f['violations']}e"
    return "-"


head = ["board"] + [c for c, _ in cols] + ["Freerouting (published)"]
lines = [[b] + [cell(rows.get(b)) for _, rows in cols] + [fr(b)] for b in boards]
tot = ["TOTAL clean / unconnected / added"]
for _, rows in cols:
    rs = [r for r in rows.values() if "unconnected" in r]
    tot.append(f"{sum(r['clean'] for r in rs)} clean, {sum(r['unconnected'] for r in rs)}u, "
               f"{sum(sum(r.get('added', {}).values()) for r in rs)}e")
frs = [rows.get(b, {}).get("freerouting") for b in boards for _, rows in cols[:1]]
tot.append(f"{sum(1 for f in frs if f and f['clean'])} clean")
lines.append(tot)
if md:
    print("| " + " | ".join(head) + " |")
    print("|" + "---|" * len(head))
    for line in lines:
        print("| " + " | ".join(line) + " |")
else:
    w = [max(len(str(x[i])) for x in [head] + lines) for i in range(len(head))]
    for line in [head] + lines:
        print("  ".join(str(x).ljust(w[i]) for i, x in enumerate(line)))
