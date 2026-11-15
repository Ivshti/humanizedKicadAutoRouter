"""No acute corners: a route never folds back on itself by more than 90 degrees, and two
routes of a net do not leave one pad's centre less than 90 degrees apart.

    kicad-python tests/test_acute.py

1. pullTight: a raw path N, E, S round a foreign pad. Straightening the N/E corner into
   one diagonal meets the S leg at 45 degrees (lte-tracker v3: XIN at U1.20); the
   shortcut is not taken and the corners stay square.
2. offSpoke: net A already leaves pad P's centre westwards. A second route comes up from
   the south and turns NE into P's centre: 45 degrees from the first (lte-tracker v3:
   USB_VDD at Q4.2, +1V1 at C2.1). It runs on north instead and ends on the first track,
   square on, outside the pad; the track it ends on is what it lands on.
3. offSpoke: a route comes straight off a via on to P's centre, from the SW (USB_DM at
   U14.4): it turns to meet the first track square on instead.
4. offSpoke: the first track leaves SE; the second runs E and turns N for a last leg
   inside the pad (VBUS_DET at R24.2). It cannot meet the SE track square on, so the
   leg inside the pad is dropped: the route ends on the pad's copper.
"""
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402

from boardModel import F, loadModel  # noqa: E402
from router import Conn, Knobs, Route, Router  # noqa: E402

MM = 1e6
v = lambda x, y: pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))
PRO = {
    "board": {"design_settings": {"rules": {"min_hole_clearance": 0.25, "min_hole_to_hole": 0.25,
                                             "min_copper_edge_clearance": 0.3}}},
    "net_settings": {"classes": [{"name": "Default", "track_width": 0.2, "clearance": 0.15,
                                  "via_diameter": 0.6, "via_drill": 0.3, "diff_pair_gap": 0.2}],
                     "netclass_patterns": []},
}
# ref, net, centre, size
PADS = (("X1", "B", (5.5, 6.3), (0.3, 0.3)),       # the pad the U turn goes round
        ("P", "A", (10.0, 10.0), (1.0, 0.6)), ("Q", "A", (6.0, 10.0), (0.6, 0.6)),
        ("R", "A", (8.25, 13.5), (0.6, 0.6)),
        ("S", "C", (16.0, 10.0), (0.54, 0.64)), ("T", "C", (17.5, 11.5), (0.6, 0.6)),
        ("U", "C", (14.5, 10.1), (0.6, 0.6)))


def build(path):
    b = pcbnew.BOARD()
    nets = {n: pcbnew.NETINFO_ITEM(b, n) for n in ("A", "B", "C")}
    for n in nets.values():
        b.Add(n)
    corners = [(0, 0), (22, 0), (22, 16), (0, 16)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(int(0.1 * MM))
        b.Add(s)
    for ref, net, p, size in PADS:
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
        pd.SetNet(nets[net])
        fp.Add(pd)
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


def lay(r, net, a, b, pts):
    pad = {p.ref: p for p in r.m.pads}
    conn = Conn(r.nextRid, net, pad[a], pad[b], "sig")
    rid = r.nextRid
    r.nextRid += 1
    items = [r.trackItem(net, F, p, q, 0.2, 0.15, rid) for p, q in zip(pts, pts[1:])]
    for it in items:
        assert not r.check(it), f"test setup: {net} {it.pts} violates clearance"
        r.sp.add(it)
        r.netItems.setdefault(it.net, set()).add(it.iid)
    r.routes[rid] = Route(rid, conn, [it.iid for it in items], [], set())
    return r.routes[rid]


def padItem(r, ref):
    pad = next(p for p in r.m.pads if p.ref == ref)
    return next(it for it in r.padItems(pad))


FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


def turns(pts):
    hs = [Router.heading(p, q) for p, q in zip(pts, pts[1:]) if p != q]
    return [Router.sharp(h1, h2) for h1, h2 in zip(hs, hs[1:])]


if __name__ == "__main__":
    path = os.path.join(tempfile.mkdtemp(), "a.kicad_pcb")
    board = build(path)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    rule = r.rules["A"]
    pad = {p.ref: p for p in r.m.pads}

    # 1. a U turn round X1: N, E, S
    conn = Conn(90, "A", pad["Q"], pad["R"], "sig")
    raw = [(5.0, 6.0), (5.0, 5.0), (6.0, 5.0), (6.0, 6.5)]
    pts, widths = r.pullTight(conn, F, raw, [True] * len(raw), rule)
    check(not any(turns(pts)), f"pullTight: no turn sharper than 90 degrees ({pts})")
    check(len(widths) == len(pts) - 1 and all(r.segOk(conn, F, p, q, w, rule)
                                             for p, q, w in zip(pts, pts[1:], widths)),
          "pullTight: every piece keeps its clearance")

    # 2. a second route on to P from the south, turning NE into the centre
    first = lay(r, "A", "P", "Q", [(10.0, 10.0), (6.0, 10.0)])
    conn = Conn(91, "A", pad["R"], pad["P"], "sig")
    pts = [(8.25, 13.5), (8.25, 11.75), (10.0, 10.0)]
    new, w, owner = r.offSpoke(conn, F, pts, [0.2, 0.2], rule, padItem(r, "P"))
    check(new == [(8.25, 13.5), (8.25, 10.0)], f"the route runs on north to the first track ({new})")
    check(len(w) == len(new) - 1, "one width per piece")
    check(owner is not None and owner.kind == "track" and owner.route == first.rid,
          "and lands on that track, outside the pad (the route hangs off it)")
    same, _, o2 = r.offSpoke(conn, F, [(8.25, 13.5), (8.25, 10.0), (10.0, 10.0)], [0.2, 0.2], rule,
                             padItem(r, "P"))
    check(o2.kind == "pad" and same[-1] == (10.0, 10.0), "a last leg square to the first track stays")

    # 3. straight off a via (a run of one piece) on to P's centre from the SW
    new, w, owner = r.offSpoke(conn, F, [(9.0, 11.0), (10.0, 10.0)], [0.2], rule, padItem(r, "P"))
    check(new == [(9.0, 11.0), (9.0, 10.0)] and len(w) == 1 and owner.kind == "track",
          f"off a via: north on to the first track ({new})")

    # 4. the first track leaves S's centre SE; a second comes in E and turns N in the pad
    lay(r, "C", "S", "T", [(16.0, 10.0), (17.5, 11.5)])
    conn = Conn(92, "C", pad["U"], pad["S"], "sig")
    pts = [(14.5, 10.1), (16.0, 10.1), (16.0, 10.0)]
    new, w, owner = r.offSpoke(conn, F, pts, [0.2, 0.2], r.rules["C"], padItem(r, "S"))
    check(new == [(14.5, 10.1), (16.0, 10.1)] and owner.kind == "pad",
          f"the leg inside the pad is dropped; the end stays on the pad ({new})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: no acute corners from pulling tight or at a shared pad")
