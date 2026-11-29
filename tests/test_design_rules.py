"""Design rules the router reads from a .kicad_dru: a rule area closed to all tracks but a
few nets (an antenna's clearance, open to its feed only), and a via-to-pad physical clearance.

    kicad-python tests/test_design_rules.py

1. The rule forms are read: NetName and NetClass exemptions, several areas, a layer.
2. A 6 x 6 mm rule area named "AE clearance" (tracks allowed, vias not) sits in the middle
   of a board, with the rule "no track but FEED's may intersect it". FEED and A each run
   left to right through its middle, held to the top layer. FEED goes straight through;
   A goes round.
3. A via-to-pad physical_clearance rule (for some parts only) is read, and with it every
   via keeps that much bare board to every pad, its own net's and inside a ball grid too.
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
from boardModel import loadModel, readAreaTrackRules, readViaPadClearance  # noqa: E402
from router import Knobs, Router  # noqa: E402
from strategy import plan  # noqa: E402
from test_best_state import MM, build, check, FAILS, v  # noqa: E402

RULES = """(version 1)
(rule "Antenna clearance: feed only"
  (condition "A.Type == 'Track' && A.NetClass != 'RF' && (A.intersectsArea('AE0 clearance') || A.intersectsArea('AE1 clearance'))")
  (constraint disallow track))
(rule "feed by name"
  (condition "A.Type == 'Track' && A.NetName != 'FEED' && A.intersectsArea('AE clearance')")
  (layer "F.Cu")
  (constraint disallow track))
(rule "vias off the connectors' pads"
  (condition "A.Type == 'Via' && B.Type == 'Pad' && (B.memberOfFootprint('J1') || B.memberOfFootprint('J2'))")
  (constraint physical_clearance (min 0.1mm)))
(rule "vias off pads"
  (condition "A.Type == 'Via' && B.Type == 'Pad'")
  (constraint physical_clearance (min 0.05mm)))
(rule "not this form"
  (condition "A.Type == 'Via' && A.intersectsArea('X')")
  (constraint disallow track))
"""

if __name__ == "__main__":
    d = tempfile.mkdtemp()
    dru = os.path.join(d, "s.kicad_dru")
    with open(dru, "w") as f:
        f.write(RULES)
    rules = readAreaTrackRules(dru)
    check(rules == [(["AE0 clearance", "AE1 clearance"], {"RF"}, set(), None),
                    (["AE clearance"], set(), {"FEED"}, "F.Cu")], f"rule forms read ({rules})")

    path = os.path.join(d, "s.kicad_pcb")
    b = build(path, [("F1", "FEED", (2, 14)), ("F2", "FEED", (28, 14)),
                     ("A1", "A", (2, 16)), ("A2", "A", (28, 16))])
    z = pcbnew.ZONE(b)
    z.SetIsRuleArea(True)
    z.SetDoNotAllowTracks(False)
    z.SetDoNotAllowVias(True)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    z.SetDoNotAllowZoneFills(False)
    z.SetZoneName("AE clearance")
    z.SetLayer(pcbnew.F_Cu)
    ol = z.Outline()
    ol.NewOutline()
    for x, y in ((12, 12), (18, 12), (18, 18), (12, 18)):
        ol.Append(v(x, y))
    b.Add(z)
    model = loadModel(b, path.replace(".kicad_pcb", ".kicad_pro"))
    model.planes = {}
    run.applyAreaRules(model, dru, print)
    r = Router(model, Knobs(), lambda m: None)
    conns, _, _ = plan(model, r, lambda m: None, [])
    r.allConns = conns
    for c in conns:
        c.strict, c.prefLayer = True, 0
    run.layersFor = lambda c: [0]
    cs = {c.net: c for c in conns}
    area = box(12, 12, 18, 18)
    for net, inside in (("FEED", True), ("A", False)):
        st, _ = r.route(cs[net], [0], (2.0, 6.0, 25.0))
        check(st == "ok", f"{net} routes")
        if st != "ok":
            continue
        tracks = [r.sp.items[i] for i in r.routes[cs[net].rid].items if r.sp.items[i].kind == "track"]
        hits = any(LineString(t.pts).buffer(t.width / 2).intersects(area) for t in tracks)
        check(hits == inside, f"{net} {'goes through' if inside else 'stays out of'} the area")
    # 3. the via-to-pad floor
    floor = readViaPadClearance(dru)
    check(floor == (0.1, True), f"via-to-pad clearance read: 0.1 mm, for some parts ({floor})")
    r.k.viaPadGapMm, r.k.viaPadFloorMm = 0.0, 0.1
    rv = 0.3   # Default's 0.6 mm via; the pad F1 is 1 mm square at (2, 14): its edge at x = 2.5
    check(not r.viaPadOk((2.5 + rv + 0.05, 14), rv), "a via 0.05 mm off a pad is refused")
    check(r.viaPadOk((2.5 + rv + 0.15, 14), rv), "a via 0.15 mm off a pad is allowed")
    check(not r.viaPadOk((2.0, 14), rv), "a via in its own pad is refused")
    r.k.viaPadFloorMm = 0.0
    check(r.viaPadOk((2.0, 14), rv, floorOnly=True), "with no rule a via may sit in its pad (floorOnly)")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: rule areas closed to all but some nets; vias keep the rules' gap to pads")
