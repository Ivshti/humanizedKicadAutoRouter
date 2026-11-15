"""Short hops re-laid when a route is built (snapVias, hopMaxMm).

    kicad-python tests/test_hops.py

1. Down a layer and straight back up: both vias go (as before).
2. A short run on B.Cu joining an inner layer to F.Cu (the lte-tracker v3 board's
   USB_DM_R: In2.Cu, 0.9 mm of B.Cu, F.Cu, three vias for 2.6 mm): the link goes on one
   end's own layer and one via does.
3. A link that would fold back on the route by more than 90 degrees is not made: the hop
   stays rather than become an acute corner (it used to be merged into one: E, then SW).
"""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402

from boardModel import B, F, loadModel  # noqa: E402
from router import Conn, Knobs, Router  # noqa: E402

MM = 1e6
v = lambda x, y: pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))
PRO = {
    "board": {"design_settings": {"rules": {"min_hole_clearance": 0.25, "min_hole_to_hole": 0.25,
                                             "min_copper_edge_clearance": 0.3}}},
    "net_settings": {"classes": [{"name": "Default", "track_width": 0.2, "clearance": 0.15,
                                  "via_diameter": 0.6, "via_drill": 0.3, "diff_pair_gap": 0.2}],
                     "netclass_patterns": []},
}
IN = 2   # an inner layer


def build(path):
    b = pcbnew.BOARD()
    b.SetCopperLayerCount(4)
    net = pcbnew.NETINFO_ITEM(b, "A")
    b.Add(net)
    corners = [(0, 0), (12, 0), (12, 10), (0, 10)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(int(0.1 * MM))
        b.Add(s)
    for ref, p in (("A1", (1, 5)), ("A2", (11, 5))):
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        b.Add(fp)
        pd = pcbnew.PAD(fp)
        pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        pd.SetShape(pcbnew.PAD_SHAPE_RECT)
        pd.SetLayerSet(pd.SMDMask())
        pd.SetSize(v(0.6, 0.6))
        pd.SetPosition(v(*p))
        pd.SetNumber("1")
        pd.SetNet(net)
        fp.Add(pd)
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


def run(layers, pts):
    return [[l, list(p), [0.2] * (len(p) - 1)] for l, p in zip(layers, pts)]


if __name__ == "__main__":
    path = os.path.join(tempfile.mkdtemp(), "h.kicad_pcb")
    board = build(path)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    pad = {p.ref: p for p in r.m.pads}
    conn = Conn(1, "A", pad["A1"], pad["A2"], "sig")
    rule = r.rules["A"]

    tight = run((F, B, F), ([(1, 5), (4, 5)], [(4, 5), (6, 5)], [(6, 5), (11, 5)]))
    r.snapVias(conn, tight, rule, False)
    check(len(tight) == 1 and tight[0][0] == F, f"F, B, F: back on F.Cu, both vias gone ({len(tight)} runs)")

    tight = run((IN, B, F), ([(1, 5), (4, 5)], [(4, 5), (4.9, 5)], [(4.9, 5), (11, 5)]))
    r.snapVias(conn, tight, rule, False)
    check(len(tight) == 2 and [t[0] for t in tight] in ([IN, F],),
          f"In, B, F: the B.Cu run goes, one via joins the inner layer to F.Cu ({[t[0] for t in tight]})")
    check(all(len(t[2]) == len(t[1]) - 1 for t in tight), "one width per piece")

    tight = run((F, B, F), ([(1, 5), (4, 5)], [(4, 5), (4, 7), (2, 7)], [(2, 7), (2, 9)]))
    r.snapVias(conn, tight, rule, False)
    check(len(tight) == 3, f"a link that would fold back from heading E to SW is not made ({len(tight)} runs)")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: short hops re-laid on one layer, never into an acute corner")
