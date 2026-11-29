"""Quality re-check: the worst routes are searched again on the finished board.

    kicad-python tests/test_recheck.py

A's two pads sit on F.Cu 6 mm apart. A was laid with a hop over a track of B that has
since been moved away (a stale hop: F.Cu, a via, 3 mm of B.Cu, a via, F.Cu). The re-check
lays A again on F.Cu with no via. C hops over D's track, which is still there and walls
C's pads off from each other on F.Cu (D runs from one board edge to the other); C keeps
its hop, exactly as it was.
"""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402

from boardModel import B, F, loadModel  # noqa: E402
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
PADS = (("A1", "A", (14, 4), 0.6), ("A2", "A", (20, 4), 0.6), ("C1", "C", (2, 8), 0.6),
        ("C2", "C", (8, 8), 0.6), ("D1", "D", (5, 0.8), 1.0), ("D2", "D", (5, 15.2), 1.0))


def build(path):
    b = pcbnew.BOARD()
    nets = {n: pcbnew.NETINFO_ITEM(b, n) for n in ("A", "C", "D")}
    for n in nets.values():
        b.Add(n)
    corners = [(0, 0), (24, 0), (24, 16), (0, 16)]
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
        pd.SetSize(v(size, size))
        pd.SetPosition(v(*p))
        pd.SetNumber("1")
        pd.SetNet(nets[net])
        fp.Add(pd)
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


def lay(r, net, a, b, pieces, vias):
    pad = {p.ref: p for p in r.m.pads}
    conn = Conn(r.nextRid, net, pad[a], pad[b], "sig")
    rule = r.rules[net]
    rid = r.nextRid
    r.nextRid += 1
    items = [r.trackItem(net, l, p, q, rule.width, rule.clearance, rid)
             for l, pts in pieces for p, q in zip(pts, pts[1:])]
    items += [r.viaItem(net, p, rule, rid) for p in vias]
    for it in items:
        assert not r.check(it), f"test setup: {net} {it.kind} {it.pts} violates clearance"
        r.sp.add(it)
        r.netItems.setdefault(it.net, set()).add(it.iid)
    r.routes[rid] = Route(rid, conn, [it.iid for it in items], [("pad", conn.a.pid), ("pad", conn.b.pid)], set())
    conn.routed, conn.rid = True, rid
    return r.routes[rid]


FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


if __name__ == "__main__":
    path = os.path.join(tempfile.mkdtemp(), "r.kicad_pcb")
    board = build(path)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    a = lay(r, "A", "A1", "A2", [(F, [(14, 4), (15.5, 4)]), (B, [(15.5, 4), (18.5, 4)]), (F, [(18.5, 4), (20, 4)])],
            [(15.5, 4), (18.5, 4)])
    lay(r, "D", "D1", "D2", [(F, [(5, 0.8), (5, 15.2)])], [])
    c = lay(r, "C", "C1", "C2", [(F, [(2, 8), (3.5, 8)]), (B, [(3.5, 8), (6.5, 8)]), (F, [(6.5, 8), (8, 8)])],
            [(3.5, 8), (6.5, 8)])
    cItems = sorted(tuple(r.sp.items[i].pts) for i in c.items)
    changed = r.recheck(lambda c: [F, B], lambda c: (2.0, 6.0, 25.0), lambda c: r.k.viaMm)
    nets = {n for n, *_ in changed}
    check(nets == {"A"}, f"only A is laid again ({changed})")
    ra = r.routes[a.conn.rid]
    items = [r.sp.items[i] for i in ra.items]
    check(not any(it.kind == "via" for it in items) and all(it.layers == (F,) for it in items),
          "A: on F.Cu, no via")
    check(r.connected(a.conn), "A: joined")
    rc = r.routes.get(c.conn.rid)
    check(rc is not None and sorted(tuple(r.sp.items[i].pts) for i in rc.items) == cItems,
          "C: its hop is put back exactly as it was")
    check(r.connected(c.conn), "C: joined")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: a stale hop is laid again on its own layer; a needed one stays")
