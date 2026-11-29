"""The lane straight out of each signal pin of a fine-pitch row part costs other connections
more, so a passing route does not wall the pins in (a power ring round a QFN did).

    kicad-python tests/test_pin_lanes.py

A row of 20 pins at 0.5 mm pitch (0.25 x 1.0 mm pads, U1) along y = 10, each pin's net
going to a pad far to the south. Net X runs from west to east 1.1 mm south of the pins'
centres, across the pins' lanes, held to the top layer. With the lanes priced it goes
round them; with pinLaneMult 1 it runs straight through them. A pin's own route goes
down its own lane at no extra price.
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import pcbnew  # noqa: E402
from shapely.geometry import LineString, box  # noqa: E402

import run  # noqa: E402
from boardModel import loadModel  # noqa: E402
from router import Knobs, Router  # noqa: E402
from strategy import plan  # noqa: E402
from test_best_state import FAILS, MM, PRO, check, v  # noqa: E402
import json  # noqa: E402

X0, Y = 10.0, 10.0


def build(path):
    b = pcbnew.BOARD()
    b.SetCopperLayerCount(4)
    corners = [(0, 0), (40, 0), (40, 30), (0, 30)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(int(0.1 * MM))
        b.Add(s)
    nets = {}

    def net(n):
        if n not in nets:
            nets[n] = pcbnew.NETINFO_ITEM(b, n)
            b.Add(nets[n])
        return nets[n]

    def pad(fp, num, p, size, n):
        pd = pcbnew.PAD(fp)
        pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        pd.SetShape(pcbnew.PAD_SHAPE_RECT)
        pd.SetLayerSet(pd.SMDMask())
        pd.SetSize(v(*size))
        pd.SetPosition(v(*p))
        pd.SetNumber(num)
        pd.SetNet(net(n))
        fp.Add(pd)
    u = pcbnew.FOOTPRINT(b)
    u.SetReference("U1")
    u.SetPosition(v(X0 + 4.75, Y - 2.0))   # the body north of the row: the pins face south
    b.Add(u)
    for k in range(20):
        pad(u, str(k + 1), (X0 + 0.5 * k, Y), (0.25, 1.0), f"P{k + 1}")
        t = pcbnew.FOOTPRINT(b)
        t.SetReference(f"T{k + 1}")
        b.Add(t)
        pad(t, "1", (X0 - 5 + 1.5 * k, 27), (1.0, 1.0), f"P{k + 1}")
    for ref, x in (("A1", 3.0), ("A2", 26.0)):
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        b.Add(fp)
        pad(fp, "1", (x, Y + 1.1), (0.6, 0.6), "X")
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


def routeX(mult):
    path = os.path.join(tempfile.mkdtemp(), "lanes.kicad_pcb")
    b = build(path)
    model = loadModel(b, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(pinLaneMult=mult), lambda m: None)
    conns, _, _ = plan(model, r, lambda m: None, [])
    r.allConns = conns
    run.layersFor = lambda c: [0]
    cs = {c.net: c for c in conns}
    x = cs["X"]
    x.strict, x.prefLayer = True, 0
    st, _ = r.route(x, [0], (2.0, 6.0, 25.0))
    tracks = [r.sp.items[i] for i in r.routes[x.rid].items if r.sp.items[i].kind == "track"] if st == "ok" else []
    p1 = cs["P1"]
    p1.strict, p1.prefLayer = True, 0
    own = r.laneCells(p1, 0, r.sp.winFor(box(X0 - 0.2, Y, X0 + 0.7, Y + 1.6).bounds))
    return st, tracks, own


if __name__ == "__main__":
    band = box(X0 - 0.2, Y + 0.5, X0 + 9.7, Y + 1.45)   # the lanes (1 mm out of the pins' ends), inside
    st, tracks, own = routeX(6.0)
    check(st == "ok", "X routes with the lanes priced")
    inLanes = sum(LineString(t.pts).intersection(band).length for t in tracks)
    check(inLanes < 0.3, f"X keeps out of the pins' lanes ({inLanes:.2f} mm in them)")
    check(own is not None and not own[:, :].all() and own.any(), "P1's own lane is not priced for P1, its neighbours' are")
    st, tracks, _ = routeX(1.0)
    inLanes = sum(LineString(t.pts).intersection(band).length for t in tracks)
    check(st == "ok" and inLanes > 5.0, f"with pinLaneMult 1 X runs straight through them ({inLanes:.2f} mm)")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: other connections keep out of the pins' lanes")
