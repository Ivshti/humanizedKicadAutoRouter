"""Judge a routed board against its input with KiCad's own DRC.

A routed board passes when KiCad lists no unconnected items and no DRC error that the input
did not already have. Errors are compared as instances (type plus the items involved and
where), so routing that fixes one error and adds another does not cancel out. Cosmetic
classes (silkscreen, text, courtyards, library checks) are the board's own business and
are not counted. KiCad stops listing at a few hundred items of one type; a report at such a
cap is marked, because nothing beyond it can be proved either way.
"""
import json
import re
import subprocess
from collections import Counter

COSMETIC = ("silk_", "text_", "courtyard", "lib_footprint", "footprint_", "malformed_courtyard",
            "pth_inside_courtyard", "npth_inside_courtyard", "nonmirrored_text", "mirrored_text",
            "invalid_outline", "isolated_copper", "unconnected_items")
CAP = 199   # KiCad 10 lists at most this many items of most types (clearance: 499)
NUM = re.compile(r"-?\d+\.\d+")


def runDrc(board, out, refill=True):
    """kicad-cli DRC as JSON; returns the report."""
    cmd = ["kicad-cli", "pcb", "drc", "--format", "json", "--severity-all", "--all-track-errors",
           "-o", str(out), str(board)]
    if refill:
        cmd.insert(3, "--refill-zones")
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
    if p.returncode not in (0, 5):   # 5: violations found
        raise RuntimeError(f"kicad-cli drc failed on {board} (exit {p.returncode}): {p.stderr[-400:]}")
    with open(out) as f:
        return json.load(f)


def instances(report):
    """Counter of error instances: (type, items with their positions to 0.01 mm)."""
    out = Counter()
    for v in report.get("violations", []):
        if v.get("severity") != "error" or v["type"].startswith(COSMETIC):
            continue
        items = []
        for it in v.get("items", []):
            if it.get("uuid", "").strip("0-") == "":
                # KiCad names some errors' second item as an arbitrary footprint with a null
                # uuid (U3 in one run, IC1 in the next): it does not identify the error
                continue
            desc = NUM.sub(lambda m: f"{float(m.group()):.2f}", it.get("description", ""))
            pos = it.get("pos", {})
            items.append((desc, round(pos.get("x", 0.0), 2), round(pos.get("y", 0.0), 2)))
        out[(v["type"], tuple(sorted(items)))] += 1
    return out


def capped(report):
    kinds = Counter(v["type"] for v in report.get("violations", []))
    return sorted(k for k, n in kinds.items() if n >= (499 if k == "clearance" else CAP))


def judge(before, after):
    """{unconnected, added: {type: n}, capped: [...], clean} for a routed board. clean says
    nothing was found; with `capped` non-empty, errors past KiCad's listing cap are unseen."""
    added = instances(after) - instances(before)
    byType = Counter()
    for (kind, _), n in added.items():
        byType[kind] += n
    cap = sorted(set(capped(before)) | set(capped(after)))
    unconnected = len(after.get("unconnected_items", []))
    return dict(unconnected=unconnected, added=dict(byType), capped=cap,
                clean=unconnected == 0 and not byType)
