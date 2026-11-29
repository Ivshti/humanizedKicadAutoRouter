"""A net's length counts its vias' barrels when the board says so, the way KiCad's skew
check does (use_height_for_length_calcs): a pair whose two wires have the same track length
but different via counts is not matched.

    kicad-python tests/test_pair_length.py

1. Layer depths: KiCad's default stack on a 1.6 mm four-layer board puts F.Cu and B.Cu
   1.565 mm apart (35 um copper, the dielectric spread evenly).
2. A net laid F -> via -> B: its length is the tracks plus that barrel; a via that joins
   only one layer adds nothing; with via height off, tracks only.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)

from boardModel import B, F, LAYER_BY_NAME, layerDepths  # noqa: E402
from test_best_state import FAILS, check, router  # noqa: E402

if __name__ == "__main__":
    r, cs, model = router([("A1", "A", (5, 15)), ("A2", "A", (20, 15))])
    z = layerDepths("", 4, 1.6)
    check(abs((z[B] - z[F]) - 1.565) < 1e-9, f"F.Cu to B.Cu: 1.565 mm ({z[B] - z[F]:.4f})")
    check(abs((z[LAYER_BY_NAME['In1.Cu']] - z[F]) - 1.565 / 3) < 1e-9, "In1.Cu a third of the way down")
    check(model.layerZ == z, "the model carries the default depths (no stackup in the file)")
    c = cs["A"]
    rule = r.ruleForConn(c)
    items = [r.trackItem("A", F, (5, 15), (10, 15), rule.width, rule.clearance, 1),
             r.viaItem("A", (10, 15), rule, 1),
             r.trackItem("A", B, (10, 15), (20, 15), rule.width, rule.clearance, 1),
             r.viaItem("A", (15, 15), rule, 1)]   # on the B track's middle: joins only B
    for it in items:
        r.sp.add(it)
        r.netItems.setdefault(it.net, set()).add(it.iid)
    model.viaHeight = True
    L = r.netLength("A")
    check(abs(L - (15 + 1.565)) < 1e-6, f"tracks plus one barrel: {L:.3f} mm (15 + 1.565)")
    model.viaHeight = False
    check(abs(r.netLength("A") - 15) < 1e-6, "with via height off: tracks only")
    if FAILS:
        print(f"FAIL: {len(FAILS)} checks")
        sys.exit(1)
    print("PASS: vias count in a net's length as KiCad counts them")
