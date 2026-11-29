"""Push and shove never ends worse than it started; copper text is an obstacle; a board
without an outline still routes.

    kicad-python tests/test_best_state.py

1. Nets B and C run straight across the board on the top layer. A must cross both and is
   held to the top layer too. Push and shove rips B and C to lay A, then rips A to lay
   them back, and so on. However the fight ends, the board must come back with B and C
   routed as they were (one connection open, not two).
2. A text label on the top copper sits between a pair of pads held to the top layer: the
   route goes round it, never through it.
3. The same pads on a board with no Edge.Cuts outline still route.
"""
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import pcbnew  # noqa: E402
from shapely.geometry import LineString  # noqa: E402

import run  # noqa: E402
from boardModel import loadModel  # noqa: E402
from router import Knobs, Router  # noqa: E402
from run import negotiate  # noqa: E402
from strategy import plan  # noqa: E402

MM = 1e6
v = lambda x, y: pcbnew.VECTOR2I(int(round(x * MM)), int(round(y * MM)))
PRO = {
    "board": {"design_settings": {"rules": {"min_hole_clearance": 0.25, "min_hole_to_hole": 0.25,
                                             "min_copper_edge_clearance": 0.3}}},
    "net_settings": {"classes": [{"name": "Default", "track_width": 0.2, "clearance": 0.15,
                                  "via_diameter": 0.6, "via_drill": 0.3, "diff_pair_gap": 0.2}],
                     "netclass_patterns": []},
}


def build(path, pads, outline=True, text=None):
    b = pcbnew.BOARD()
    b.SetCopperLayerCount(4)
    nets = {}
    for _, net, _ in pads:
        if net not in nets:
            nets[net] = pcbnew.NETINFO_ITEM(b, net)
            b.Add(nets[net])
    if outline:
        corners = [(0, 0), (30, 0), (30, 30), (0, 30)]
        for (ax, ay), (bx, by) in zip(corners, corners[1:] + corners[:1]):
            s = pcbnew.PCB_SHAPE(b)
            s.SetShape(pcbnew.SHAPE_T_SEGMENT)
            s.SetStart(v(ax, ay))
            s.SetEnd(v(bx, by))
            s.SetLayer(pcbnew.Edge_Cuts)
            s.SetWidth(int(0.1 * MM))
            b.Add(s)
    for ref, net, p in pads:
        fp = pcbnew.FOOTPRINT(b)
        fp.SetReference(ref)
        b.Add(fp)
        pd = pcbnew.PAD(fp)
        pd.SetAttribute(pcbnew.PAD_ATTRIB_SMD)
        pd.SetShape(pcbnew.PAD_SHAPE_RECT)
        pd.SetLayerSet(pd.SMDMask())
        pd.SetSize(v(1.0, 1.0))
        pd.SetPosition(v(*p))
        pd.SetNumber("1")
        pd.SetNet(nets[net])
        fp.Add(pd)
    if text:
        t = pcbnew.PCB_TEXT(b)
        t.SetText(text[0])
        t.SetPosition(v(*text[1]))
        t.SetLayer(pcbnew.F_Cu)
        t.SetTextSize(v(3.0, 3.0))
        t.SetTextThickness(int(0.4 * MM))
        b.Add(t)
    b.Save(path)
    with open(path.replace(".kicad_pcb", ".kicad_pro"), "w") as f:
        json.dump(PRO, f)
    return pcbnew.LoadBoard(path)


def router(pads, **kw):
    path = os.path.join(tempfile.mkdtemp(), "s.kicad_pcb")
    b = build(path, pads, **kw)
    model = loadModel(b, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    r = Router(model, Knobs(), lambda m: None)
    conns, _, _ = plan(model, r, lambda m: None, [])
    r.allConns = conns
    for c in conns:
        c.strict, c.prefLayer = True, 0     # every net held to the top layer
    run.layersFor = lambda c: [0]
    return r, {c.net: c for c in conns}, model


def geometry(r, c):
    return sorted((it.kind, it.layers, tuple(sorted(tuple(round(c, 3) for c in p) for p in it.pts))) for it in
                  (r.sp.items[i] for i in r.routes[c.rid].items))


FAILS = []


def check(cond, what):
    print(("ok   " if cond else "FAIL ") + what)
    if not cond:
        FAILS.append(what)


if __name__ == "__main__":
    # 1. a fight that loses: A against B and C, all on the top layer
    r, cs, _ = router([("A1", "A", (0.9, 15)), ("A2", "A", (29.1, 15)),
                       ("B1", "B", (12, 0.9)), ("B2", "B", (12, 29.1)),
                       ("C1", "C", (18, 0.9)), ("C2", "C", (18, 29.1))])
    for n in ("B", "C"):
        st, _ = r.route(cs[n], [0], (2.0, 6.0, 25.0))
        check(st == "ok", f"{n} routed straight across")
    before = {n: geometry(r, cs[n]) for n in ("B", "C")}
    snap = r.snapshot()
    # the losing trade by hand: rip B and C, lay A; then the snapshot puts B and C back
    for n in ("B", "C"):
        r.rip(cs[n].rid)
    st, _ = r.route(cs["A"], [0], (2.0, 6.0, 25.0))
    check(st == "ok" and r.openCount(list(cs.values())) == 2, "A laid with B and C ripped: two open")
    r.restoreSnapshot(snap)
    check(r.openCount(list(cs.values())) == 1 and not r.connected(cs["A"]), "the snapshot is back: one open, A")
    check(all(geometry(r, cs[n]) == before[n] for n in ("B", "C")), "B and C are exactly as they were")
    check(not any(r.sp.violations(it.net, it.layers, it.geom, it.clearance)
                  for it in r.sp.items.values() if it.kind == "track"), "no restored track clashes")
    # and push and shove itself, however the fight goes, ends no worse than it started
    negotiate(r, [cs["A"]], lambda m: None, maxRounds=6)
    open_ = r.openCount(list(cs.values()))
    check(open_ <= 1, f"push and shove ends with at most the one connection open ({open_})")
    # 2. copper text between two pads on the top layer
    r, cs, model = router([("D1", "D", (5, 15)), ("D2", "D", (25, 15))], text=("XX", (15, 15)))
    check(len(model.copper) == 1, "the text is read as copper")
    st, _ = r.route(cs["D"], [0], (2.0, 6.0, 25.0))
    check(st == "ok", "D routes")
    if st == "ok":
        shape = model.copper[0][0]
        tracks = [r.sp.items[i] for i in r.routes[cs["D"].rid].items]
        gap = min(LineString(it.pts).distance(shape) - it.width / 2 for it in tracks if it.kind == "track")
        check(gap >= 0.15 - 1e-3, f"D clears the text by the clearance ({gap:.3f} mm)")
    # 3. no outline
    r, cs, model = router([("E1", "E", (5, 15)), ("E2", "E", (25, 15))], outline=False)
    check(model.outlineGuessed, "a missing outline is replaced by a box round the parts")
    st, _ = r.route(cs["E"], [0], (2.0, 6.0, 25.0))
    check(st == "ok", "E routes on a board with no outline")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: best state kept, copper text avoided, no outline needed")
