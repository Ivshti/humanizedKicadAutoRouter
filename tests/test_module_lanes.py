"""A module's own nets may run under its body, between its pad rows; other nets may not.

    kicad-python tests/test_module_lanes.py

U1 is a module (courtyard 14 x 12 mm) with a bottom row of pins and an inner row under
its body, like the SIM7080G on the lte-tracker v3 board. SIG runs from U1's bottom-row
pin at the east end to T, west of the module. Walls of other nets close the way round the
module on F.Cu, so on F.Cu the only way is the lane between U1's two pad rows. Before,
every track kept out from under the body except within escapeMm of its own pads, so SIG
had no way on F.Cu (on the v3 board SIM_CLK dropped to In2/F.Cu with 4 vias, where the
owner ran it under the modem on B.Cu with none). OTH, which is not U1's, still has no
way under U1.

Then the north wall leaves a lane along the board edge: OTH is routed round U1 that way,
and pulling the route tight must not cut straight under U1 (the exact check knows nothing
of bodies; the shortcut went under the module the search had gone round).
"""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402
from shapely.geometry import box  # noqa: E402

from boardModel import F, loadModel  # noqa: E402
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


def addPad(fp, net, num, centre, size):
    pd = pcbnew.PAD(fp)
    pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    pd.SetShape(pcbnew.PAD_SHAPE_RECT)
    pd.SetLayerSet(pd.SMDMask())
    pd.SetSize(v(*size))
    pd.SetPosition(v(*centre))
    pd.SetNumber(str(num))
    pd.SetNet(net)
    fp.Add(pd)


def build(path, northLane=False):
    b = pcbnew.BOARD()
    names = ["SIG", "OTH", "W"] + [f"N{i}" for i in range(5, 15)] + [f"I{i}" for i in range(5, 16)]
    nets = {n: pcbnew.NETINFO_ITEM(b, n) for n in names}
    for n in nets.values():
        b.Add(n)
    corners = [(0, 0), (20, 0), (20, 14), (0, 14)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(int(0.1 * MM))
        b.Add(s)
    u1 = pcbnew.FOOTPRINT(b)
    u1.SetReference("U1")
    b.Add(u1)
    for x in range(5, 16):      # bottom row: SIG at the east end
        addPad(u1, nets["SIG" if x == 15 else f"N{x}"], x, (x, 12.0), (0.6, 1.0))
    for x in range(5, 16):      # inner row, under the body
        addPad(u1, nets[f"I{x}"], 100 + x, (x, 8.0), (0.6, 1.0))
    pts = [(3, 1), (17, 1), (17, 13), (3, 13)]
    for (ax, ay), (bx, by) in zip(pts, pts[1:] + pts[:1]):
        s = pcbnew.PCB_SHAPE(u1)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.F_CrtYd)
        s.SetWidth(int(0.05 * MM))
        u1.Add(s)
    # walls of another net close the way round the module to the south and the north
    north = ("W2", (10.5, 1.45), (17.0, 0.9)) if northLane else ("W2", (10.5, 1.05), (17.0, 1.5))
    for ref, centre, size in (("W1", (10.5, 13.2), (17.0, 0.6)), north):
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        b.Add(fp)
        addPad(fp, nets["W"], 1, centre, size)
    for ref, net, centre in (("T", "SIG", (1.5, 10.0)), ("O1", "OTH", (1.5, 6.0)),
                             ("O2", "OTH", (18.5, 6.0))):
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        b.Add(fp)
        addPad(fp, nets[net], 1, centre, (0.6, 0.6))
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


if __name__ == "__main__":
    path = os.path.join(tempfile.mkdtemp(), "m.kicad_pcb")
    board = build(path)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    pad = {(p.ref, p.net): p for p in r.m.pads}
    check("U1" in getattr(r, "pinnedBodies", ()), "U1 has pins under its body")
    sig = Conn(1, "SIG", pad[("U1", "SIG")], pad[("T", "SIG")], "sig")
    st, route = r.route(sig, [F])
    check(st == "ok" and route is not None, f"SIG is routed on F.Cu ({st})")
    if route is not None:
        body = box(4, 2, 16, 12)
        tracks = [r.sp.items[i] for i in route.items if r.sp.items[i].kind == "track"]
        lane = [t for t in tracks if t.geom.intersects(body) and 8.5 < t.pts[0][1] < 11.5
                and 8.5 < t.pts[1][1] < 11.5]
        check(lane, "through the lane between U1's pad rows")
        check(all(not r.check(t, ignore=(t.iid,)) for t in tracks), "keeping its clearance")
    oth = Conn(2, "OTH", pad[("O1", "OTH")], pad[("O2", "OTH")], "sig")
    st, _ = r.route(oth, [F])
    check(st == "fail", f"OTH, not U1's net, does not pass under U1 ({st})")
    # with a lane round the north of U1
    path = os.path.join(tempfile.mkdtemp(), "n.kicad_pcb")
    board = build(path, northLane=True)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    pad = {(p.ref, p.net): p for p in r.m.pads}
    oth = Conn(2, "OTH", pad[("O1", "OTH")], pad[("O2", "OTH")], "sig")
    st, route = r.route(oth, [F])
    check(st == "ok" and route is not None, f"OTH goes round U1 by the north lane ({st})")
    if route is not None:
        under = [r.sp.items[i].pts for i in route.items if r.sp.items[i].kind == "track"
                 and r.sp.items[i].geom.intersects(box(4.2, 2.2, 15.8, 11.8))]
        check(not under, f"pulled tight, it still does not cut under U1 ({under})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: a module's own nets use the lanes under it; other nets keep out")
