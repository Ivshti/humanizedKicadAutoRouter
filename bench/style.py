#!/usr/bin/env python3
"""Corner and segment style of a routed .kicad_pcb (no KiCad needed).

    python3 style.py board.kicad_pcb [more.kicad_pcb ...]

A corner is a point where exactly two track segments of one net meet on one layer, with no
via and no third segment there. Its angle is the inside angle between the two legs
(180 = straight on, 0 = a hairpin that runs out and back). Counts:
  acute      inside angle < 90 deg (under45: < 45 deg; hairpin: < 5 deg, out-and-back stubs)
  right      90 deg (+-1)
  sharp      91..134 deg (sharper than a 45-degree bend)
  short      segments shorter than 0.05 mm
  offAngle   segments not at a multiple of 45 deg (+-1)
  vias       every via; signalVias: those of nets with no zone (not a plane or pour net)
  lengthMm   total track length
"""
import json
import math
import re
import sys
from collections import defaultdict

SEG = re.compile(r"\(segment\s+\(start ([-\d.]+) ([-\d.]+)\)\s+\(end ([-\d.]+) ([-\d.]+)\)\s+\(width ([-\d.]+)\)"
                 r"\s+\(layer \"?([^\s\")]+)\"?\)(?:\s+\(locked [^)]*\))?\s+\(net (\d+|\"[^\"]*\")\)")
ZONE_NET = re.compile(r"\(zone\s+\(net (\d+|\"[^\"]*\")\)")
VIA = re.compile(r"\(via(?:\s+\w+)*\s+\(at ([-\d.]+) ([-\d.]+)\)[\s\S]*?\(net (\d+|\"[^\"]*\")\)")


def key(x, y):
    return (round(float(x), 4), round(float(y), 4))


def style(path):
    text = open(path, encoding="utf-8", errors="ignore").read()
    segs = []
    for m in SEG.finditer(text):
        x1, y1, x2, y2, w, layer, net = m.groups()
        segs.append((key(x1, y1), key(x2, y2), layer, net))
    vias = {(key(m.group(1), m.group(2)), m.group(3)) for m in VIA.finditer(text)}
    poured = set(ZONE_NET.findall(text))
    signalVias = sum(1 for _, net in vias if net not in poured and net not in ('0', '""'))
    length = sum(math.dist(a, b) for a, b, _, _ in segs)
    ends = defaultdict(list)
    short = offAngle = 0
    for i, (a, b, layer, net) in enumerate(segs):
        L = math.dist(a, b)
        if L < 0.05 - 1e-6:   # nm-exact: a 0.05 mm segment parses as 0.04999...
            short += 1
        if L > 1e-9:
            ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 45
            if min(ang, 45 - ang) > 1.0:
                offAngle += 1
        ends[(a, layer, net)].append((i, b))
        ends[(b, layer, net)].append((i, a))
    acute = under45 = hairpin = right = sharp = corners = 0
    for (p, layer, net), legs in ends.items():
        if len(legs) != 2 or (p, net) in vias:
            continue
        (_, q1), (_, q2) = legs
        v1 = (q1[0] - p[0], q1[1] - p[1])
        v2 = (q2[0] - p[0], q2[1] - p[1])
        n1, n2 = math.hypot(*v1), math.hypot(*v2)
        if n1 < 1e-9 or n2 < 1e-9:
            continue
        cos = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
        inside = math.degrees(math.acos(cos))
        if inside > 179.0:
            continue   # straight on: a split segment, not a corner
        corners += 1
        if inside < 90.0 - 1.0:
            acute += 1
            hairpin += inside < 5.0
            under45 += inside < 45.0
        elif inside <= 91.0:
            right += 1
        elif inside < 135.0 - 1.0:
            sharp += 1
    return dict(segments=len(segs), corners=corners, acute=acute, under45=under45, hairpin=hairpin, right=right,
                sharp=sharp, short=short, offAngle=offAngle, vias=len(vias), signalVias=signalVias,
                lengthMm=round(length, 1))


if __name__ == "__main__":
    for p in sys.argv[1:]:
        print(p, json.dumps(style(p)))
