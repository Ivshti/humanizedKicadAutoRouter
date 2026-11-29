"""Ground copper that reaches no ground pad is found on every copper layer, inner planes
too: a via on a piece of plane sealed off from the rest (the EUC-VESC board: thermal
reliefs round a field of through-hole ground pads cut small pieces out of the plane, and
stitching vias landed in them) floats, and KiCad lists it unconnected.

    kicad-python tests/test_floating_ground.py

A four-layer board: a ground plane on In1.Cu over the whole board with a 4 mm square hole,
and a 2 mm square island of the same net inside the hole. A ground pad on F.Cu with a via
to the plane; a second via on the plane; a third on the island. Only the third floats.
"""
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

import pcbnew  # noqa: E402

import run  # noqa: E402
from boardModel import fillZones, stackOf  # noqa: E402
from test_best_state import FAILS, MM, check, v  # noqa: E402


def zone(b, net, outline, hole=None):
    z = pcbnew.ZONE(b)
    z.SetLayer(pcbnew.In1_Cu)
    z.SetNet(net)
    o = z.Outline()
    o.NewOutline()
    for p in outline:
        o.Append(v(*p))
    if hole:
        h = o.NewHole()
        for x, y in hole:
            o.Append(int(round(x * MM)), int(round(y * MM)), 0, h)
    z.SetLocalClearance(int(0.2 * MM))
    z.SetMinThickness(int(0.2 * MM))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
    b.Add(z)


def via(b, net, p):
    t = pcbnew.PCB_VIA(b)
    t.SetPosition(v(*p))
    t.SetViaType(pcbnew.VIATYPE_THROUGH)
    t.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
    t.SetWidth(int(0.6 * MM))
    t.SetDrill(int(0.3 * MM))
    t.SetNet(net)
    b.Add(t)
    return t


if __name__ == "__main__":
    b = pcbnew.BOARD()
    b.SetCopperLayerCount(4)
    gnd = pcbnew.NETINFO_ITEM(b, "GND")
    b.Add(gnd)
    corners = [(0, 0), (30, 0), (30, 30), (0, 30)]
    for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
        s = pcbnew.PCB_SHAPE(b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(v(ax, ay))
        s.SetEnd(v(bx, by))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(int(0.1 * MM))
        b.Add(s)
    zone(b, gnd, [(1, 1), (29, 1), (29, 29), (1, 29)], hole=[(18, 18), (22, 18), (22, 22), (18, 22)])
    zone(b, gnd, [(19, 19), (21, 19), (21, 21), (19, 21)])     # the sealed-off island
    fp = pcbnew.FOOTPRINT(b)
    fp.SetReference("C1")
    b.Add(fp)
    pd = pcbnew.PAD(fp)
    pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
    pd.SetShape(pcbnew.PAD_SHAPE_RECT)
    pd.SetLayerSet(pd.SMDMask())
    pd.SetSize(v(1.0, 1.0))
    pd.SetPosition(v(5, 5))
    pd.SetNumber("1")
    pd.SetNet(gnd)
    fp.Add(pd)
    fan = via(b, gnd, (5, 5))          # the pad's own via, in the pad, down to the plane
    stitch = via(b, gnd, (10, 10))     # on the plane
    lost = via(b, gnd, (20, 20))       # on the island
    path = os.path.join(tempfile.mkdtemp(), "f.kicad_pcb")
    b.Save(path)
    b = pcbnew.LoadBoard(path)
    stackOf(b)
    fillZones(b)
    floating = run.floatingGround(b)
    where = sorted((round(t.GetPosition().x / MM, 1), round(t.GetPosition().y / MM, 1)) for t in floating)
    check(where == [(20.0, 20.0)], f"only the via on the island floats ({where})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: ground copper on a sealed-off piece of inner plane is found")
