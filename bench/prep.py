"""Resave a board with KiCad 10's pcbnew so every router benched gets the identical input.

    $KPY prep.py SRC.kicad_pcb DST.kicad_pcb [--rip]

--rip removes every track, arc and via and every zone on an outer copper layer (inner planes stay),
so an already-routed board becomes an unrouted bench input.
Prints the Default net class (track, clearance, via, drill) as JSON on the last line.
"""
import json
import sys

import pcbnew

src, dst = sys.argv[1], sys.argv[2]
rip = "--rip" in sys.argv[3:]
board = pcbnew.LoadBoard(src)
if rip:
    for t in list(board.GetTracks()):
        board.Delete(t)
    outer = {pcbnew.F_Cu, pcbnew.B_Cu}
    for z in list(board.Zones()):
        if z.GetIsRuleArea():
            continue
        if set(z.GetLayerSet().CuStack()) & outer:
            board.Delete(z)
pcbnew.SaveBoard(dst, board)
nc = board.GetDesignSettings().m_NetSettings.GetDefaultNetclass()
mm = pcbnew.ToMM
print(json.dumps({"track": mm(nc.GetTrackWidth()), "clearance": mm(nc.GetClearance()),
                  "via": mm(nc.GetViaDiameter()), "drill": mm(nc.GetViaDrill()),
                  "layers": board.GetCopperLayerCount()}))
