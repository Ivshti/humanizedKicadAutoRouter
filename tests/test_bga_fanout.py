"""A ball grid is fanned out before routing: each inner ball whose net leaves the part gets
a short track and a via in the gap beside it, away from the grid's centre.

    kicad-python tests/test_bga_fanout.py

A 6 x 6 grid at 0.8 mm pitch, balls 0.4 mm. The four balls in the middle (inside the outer
two rings) each have a net to a pad outside the part; two balls of the outer ring have one
too. The four inner balls get their via, each on the diagonal away from the centre (no two
in one gap); the outer balls get none. Then everything routes, from those vias.
"""
import json
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import pcbnew  # noqa: E402

import run  # noqa: E402
from boardModel import loadModel  # noqa: E402
from router import Knobs, Router  # noqa: E402
from run import negotiate  # noqa: E402
from strategy import plan  # noqa: E402
from test_best_state import FAILS, MM, PRO, check, v  # noqa: E402

PITCH = 0.8
X0, Y0 = 12.0, 12.0   # the grid's first ball


def build(path):
    b = pcbnew.BOARD()
    b.SetCopperLayerCount(4)
    corners = [(0, 0), (30, 0), (30, 30), (0, 30)]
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
        pd.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        pd.SetLayerSet(pd.SMDMask())
        pd.SetSize(v(size, size))
        pd.SetPosition(v(*p))
        pd.SetNumber(num)
        if n:
            pd.SetNet(net(n))
        fp.Add(pd)
    u = pcbnew.FOOTPRINT(b)
    u.SetReference("U1")
    u.SetPosition(v(X0 + 2.5 * PITCH, Y0 + 2.5 * PITCH))
    b.Add(u)
    inner = {(2, 2): "S1", (2, 3): "S2", (3, 2): "S3", (3, 3): "S4", (0, 0): "S5", (5, 2): "S6"}
    for i in range(6):
        for j in range(6):
            pad(u, f"{chr(65 + i)}{j + 1}", (X0 + j * PITCH, Y0 + i * PITCH), 0.4, inner.get((i, j)))
    # each net's far end: a pad well outside the grid
    far = {"S1": (5, 5), "S2": (25, 5), "S3": (5, 25), "S4": (25, 25), "S5": (5, 12), "S6": (25, 16)}
    for n, p in far.items():
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference("T" + n[1:])
        b.Add(fp)
        pad(fp, "1", p, 1.0, n)
    b.Save(path)
    pro = json.loads(json.dumps(PRO))
    pro["net_settings"]["classes"][0].update(track_width=0.15, clearance=0.12, via_diameter=0.45, via_drill=0.2)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(pro, f)
    return pcbnew.LoadBoard(path)


if __name__ == "__main__":
    path = os.path.join(tempfile.mkdtemp(), "bga.kicad_pcb")
    board = build(path)
    model = loadModel(board, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    check(r.gridArray("U1") is not None, "U1 is a ball grid")
    lines = []
    laid = run.bgaFanout(r, board, model, lines.append)
    check(len(laid) == 8, f"four inner balls fanned out: a track and a via each ({len(laid)} items; {lines})")
    vias = [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]
    cx, cy = X0 + 2.5 * PITCH, Y0 + 2.5 * PITCH
    byNet = {t.GetNetname(): (t.GetPosition().x / MM, t.GetPosition().y / MM) for t in vias}
    check(sorted(byNet) == ["S1", "S2", "S3", "S4"], f"only the inner balls get a via ({sorted(byNet)})")
    away = all(math.dist(p, (cx, cy)) > math.dist(((X0 + j * PITCH), (Y0 + i * PITCH)), (cx, cy))
               for (i, j), n in {(2, 2): "S1", (2, 3): "S2", (3, 2): "S3", (3, 3): "S4"}.items()
               for p in [byNet.get(n, (cx, cy))])
    check(away and len(set(byNet.values())) == 4, "each via is in the gap away from the centre, one per gap")
    conns, _, _ = plan(model, r, lambda m: None, [])
    r.allConns = conns
    negotiate(r, list(conns), lambda m: None, maxRounds=10)
    routes = [rt.conn for rt in r.routes.values()]
    check(len(routes) == 6 and all(r.connected(c) for c in routes), f"every net routes ({len(routes)} routes)")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: inner balls fanned out before routing, and routed from their vias")
