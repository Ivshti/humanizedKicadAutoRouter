"""Via tidying moves a via in line with its pad and takes the leg inside the pad along.

    kicad-python tests/test_via_tidy.py

Net A leaves a long pad (1.7 x 0.8 mm, a module's pin) the way a search leaves it: a short
diagonal leg from the pad's centre to where the raster path started, inside the pad, then
a straight run to a via a stub away from the pad's axis, B.Cu to a second via, and F.Cu to
the other pad. Via tidying moves the first via in line with the pad's centre. The leg on to
the centre must go with the old stub: left behind it is a spur with a free end in the pad,
making a 45-degree corner with the new stub at the centre (the lte-tracker v3 board's
MDM_TXD at U4.1 and QSPI_SD3 at U1.51).
"""
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402
from shapely.geometry import Point  # noqa: E402

from boardModel import B, F, loadModel  # noqa: E402
from router import Conn, Knobs, Route, Router  # noqa: E402

MM = 1e6
v = lambda x, y: pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))
PRO = {
    "board": {"design_settings": {"rules": {"min_hole_clearance": 0.25, "min_hole_to_hole": 0.25,
                                             "min_copper_edge_clearance": 0.3}}},
    "net_settings": {"classes": [{"name": "Default", "track_width": 0.127, "clearance": 0.1,
                                  "via_diameter": 0.5, "via_drill": 0.3, "diff_pair_gap": 0.2}],
                     "netclass_patterns": []},
}
PADS = (("U1", "A", (5, 5), (1.7, 0.8)), ("U2", "A", (14, 8), (0.8, 0.8)))


def build(path):
    b = pcbnew.BOARD()
    net = pcbnew.NETINFO_ITEM(b, "A")
    b.Add(net)
    corners = [(0, 0), (20, 0), (20, 14), (0, 14)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(int(0.1 * MM))
        b.Add(s)
    for ref, _, p, size in PADS:
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        b.Add(fp)
        pd = pcbnew.PAD(fp)
        pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        pd.SetShape(pcbnew.PAD_SHAPE_RECT)
        pd.SetLayerSet(pd.SMDMask())
        pd.SetSize(v(*size))
        pd.SetPosition(v(*p))
        pd.SetNumber("1")
        pd.SetNet(net)
        fp.Add(pd)
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


def lay(r, pieces, vias):
    """pieces: [(layer, [points])]; vias: [points]. One route of net A from U1 to U2."""
    pad = {p.ref: p for p in r.m.pads}
    conn = Conn(1, "A", pad["U1"], pad["U2"], "sig")
    rule = r.rules["A"]
    rid = r.nextRid
    r.nextRid += 1
    items = [r.trackItem("A", l, p, q, rule.width, rule.clearance, rid)
             for l, pts in pieces for p, q in zip(pts, pts[1:])]
    items += [r.viaItem("A", p, rule, rid) for p in vias]
    for it in items:
        assert not r.check(it), f"test setup: {it.kind} {it.pts} violates clearance"
        r.sp.add(it)
        r.netItems.setdefault(it.net, set()).add(it.iid)
    r.routes[rid] = Route(rid, conn, [it.iid for it in items], [], set())
    conn.routed, conn.rid = True, rid
    return r.routes[rid]


FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


if __name__ == "__main__":
    path = os.path.join(tempfile.mkdtemp(), "t.kicad_pcb")
    board = build(path)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    ctr, landed, via1 = (5.0, 5.0), (4.775, 5.225), (3.5, 5.225)
    # the B.Cu run goes on diagonally from where the via lands in line with the pad
    d0 = round(math.dist(ctr, via1), 3)
    via2 = (ctr[0] + d0 + 3.0, 8.0)
    route = lay(r, [(F, [ctr, landed, via1]), (B, [via1, via2]), (F, [via2, (14.0, 8.0)])], [via1, via2])
    n = r.tidyVias()
    check(n == 1, f"the via a stub away from U1's axis is moved ({n})")
    items = [r.sp.items[i] for i in route.items]
    front = [it for it in items if it.kind == "track" and it.layers == (F,)]
    pad = next(p for p in r.m.pads if p.ref == "U1")
    inPad = [it for it in front if all(pad.poly.buffer(1e-3).contains(Point(q)) for q in it.pts)]
    check(not inPad, f"no piece of the route is left lying inside U1's pad ({[it.pts for it in inPad]})")
    ends = {}
    for it in front:
        for q in it.pts:
            ends.setdefault((round(q[0], 4), round(q[1], 4)), []).append(it)
    atCentre = ends.get(ctr, [])
    check(len(atCentre) == 1, f"one track leaves U1's centre ({len(atCentre)})")
    vias = [it.pts[0] for it in items if it.kind == "via"]
    if atCentre:
        p, q = atCentre[0].pts
        far = q if math.dist(p, ctr) < 1e-6 else p
        check(far in vias and abs(far[1] - ctr[1]) < 1e-6, f"straight along the pad's long axis to the via ({far})")
    check(len(vias) == 2, f"still two vias ({len(vias)})")
    check(all(not r.check(it, ignore=(it.iid,)) for it in items), "every item keeps its clearance")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: a moved via takes the leg inside its pad along")
