"""Router core: search, commit with exact verification, rip-up with dependency tracking.

A connection joins two copper components of one net (or a component and a plane).
The search runs on a cost raster built for that connection; the found path becomes
real geometry (tracks + vias), is pulled tight, and is verified exactly before it is
committed. Negotiation mode lets a search cross other routes at a price and rips the
routes it crossed; they go back on the queue.
"""
import contextlib
import copy
import ctypes
import math
import os
import re
import time
from dataclasses import dataclass, field

import numpy as np
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

import native
from boardModel import B, F, KICAD_LAYERS, LAYER_NAMES, PHYSICAL, defaultPlaneLayers
from native import edt, edtNear
from space import HARD, Item, Space

# shapely's round shapes are polygons inside the true circle; scale them so the polygon
# lies outside it and every clearance it passes holds for the real round copper
CIRC = 1 / math.cos(math.pi / 64)


@dataclass
class Knobs:
    grid: float = 0.025
    margin: float = 0.02
    signalWidth: float = 0.0     # signal track width; 0 = the board's Default net class width
    seed: int = 0                # 0: the routing order as planned; another: each connection's
                                 # place in it shaken a little (reproducibly), to try other orders
    powerWidth: dict = field(default_factory=lambda: {"Power": 0.5, "Rail": 0.3})
    fatten: bool = False         # power copper widened to the widest that fits (2 mm down to
                                 # 0.6 mm, capped by the pads it lands on), so a net's tracks
                                 # overlap into a small pour. Off: a power track keeps its class
                                 # width, or the width its --flows current needs (the Ambire
                                 # signer's owner, 2026-10-23: "random slabs of thick trace")
    turn45Mm: float = 0.1
    turn90Mm: float = 0.5
    viaMm: float = 5.0
    otherLayerMult: float = 2.5
    neckMm: float = 0.5          # a power track may neck down only this close to a pad of its
                                 # own that is narrower than the track; elsewhere it keeps its
                                 # width or the route fails
    escapeMm: float = 1.5        # body keep-outs do not apply this close to the route's own pads
    escapeViaMm: float = 4.0     # a bundle member's vias belong this close to its pads (or at
                                 # a planned layer change)
    farViaMult: float = 5.0      # a via anywhere else costs this many vias
    attractMult: float = 0.55    # bundle members pay this much less one pitch from a sibling
    hugMult: float = 0.8         # signals pay this much less one clearance from other wiring
    pairMult: float = 0.3        # a pair's second net pays this much less at the pair gap
    thermalPenalty: float = 2.0  # cost added on GND pads' thermal spoke corridors
    thermalHard: bool = True     # other nets may not cross those corridors at all (except
                                 # within 0.3 mm of their own pads, to get out of a pin row)
    fanoutViaGapMm: float = 0.25 # bare board between a GND fanout via's ring and any pad edge
    viaPadGapMm: float = 0.2     # bare board between any via's ring and any pad edge, its own
                                 # net's too (a via crowding a pad, or in it, reads as a defect:
                                 # the Ambire signer's owner, 2026-10-25); GND fanouts use
                                 # fanoutViaGapMm
    pinLaneMm: float = 1.0       # the lane straight out of each signal pin of a fine-pitch row part
    pinLaneMult: float = 6.0     # ... costs other connections this much more (power rings round a
                                 # QFN walled its pins in: CoreOne's xCORE-200, the Nano v3's P4)
    innerPlanes: int = -1        # a board with no inner zones of its own: how many of the default
                                 # stack's plane layers to keep (-1: one on four layers, S/G/S/S, In2
                                 # routed as a person does on a dense board: 7 PCBench boards 160 ->
                                 # 75 open, none worse; all of them on six or more)
    bgaFanout: bool = True       # before routing, every inner ball of a ball grid whose net leaves
                                 # it gets its via (a dogbone), as a person fans a BGA out first
    viaPadFloorMm: float = 0.0   # the design rules' via-to-pad physical clearance: every via,
                                 # in a ball grid too, its own net's pads included
    hopMaxMm: float = 6.0        # a route that drops a layer and comes straight back within
                                 # this much is laid on its own layer when that fits (was 1 mm)
    fanoutInsideMult: float = 3.0  # a fanout pays this much more where its via does not belong:
                                 # inside a small part's outline (via on the far side), or just
                                 # outside a chip's pin ring (via inside the ring, under the body)
    fanoutParts: str = "caps-ics"  # which pads of a net poured on the outer layers (GND) get
                                 # their own via: "all"; "caps-ics" = capacitors and multi-pin
                                 # parts other than connectors, the rest take the pour and get a
                                 # via only if the pour misses them; "none" = every pad takes
                                 # the pour, stitching feeds it and a pad it misses is reported.
                                 # Pads of plane nets with no outer pour always get their via.
    gndRepair: str = "report"    # under fanoutParts "none", a GND pad the pour misses after
                                 # routing: "report" lists it and adds no copper (the designer
                                 # decides; the Ambire signer's owner, 2026-10-23: router GND
                                 # tracks are slop); "join" ties it: a track to the pour, a via
                                 # in an exposed pad or a chip's pin ring, a via beside it last
    blockLayer: str = "free"     # "own": wiring inside a block stays on its parts' layer, the
                                 # other outer layer is left to the bundles (relaxed only for a
                                 # connection that cannot be routed that way)
    bodyMinAreaMm2: float = 40.0
    jumps: bool = True           # a signal may pass under a two-pad part (an 0402 resistor),
                                 # straight between its pads, at exact clearance: a person's
                                 # "jump" (the Ambire signer's owner, 2026-10-23)
    jumpMult: float = 1.3        # cost of a cell in such a jump channel
    ownBodyMult: float = 2.5     # a module's own net pays this much more per mm under the
                                 # module's body (pinnedBodies): its lanes when they save real
                                 # length or vias, not a weave through the pad field
    nudge: bool = False          # the designer's copper may be nudged aside, the way a person
                                 # makes room: a blocking piece is lifted, the blocked route laid,
                                 # and the piece laid again along its old path (Router.nudge)
    nudgeLenSlack: float = 1.3   # a nudged piece may grow to this much of its length ...
    nudgeLenAddMm: float = 1.0   # ... plus this, on its own layers, with no more vias
    nudgeHug: float = 0.25       # cost of a cell near the piece's old path, while re-laying it
    nudgeMaxPieces: int = 3      # most pieces one route or pair may nudge
    stitchPitchMm: float = 4.0
    stitch: bool = True          # stitch the outer ground pours to the plane after routing
    stitchPadGapMm: float = 0.5  # bare board between a stitching or return via and any pad
    stitchPerIsland: int = 2     # vias (or through-hole pads) every piece of outer pour gets
    ampRiseC: float = 20.0
    outerUm: float = 35.0
    ampMargin: float = 1.08
    hweight: float = 1.15
    minHeuristic: float = 0.3    # floor on the estimate's scale (search speed vs. optimality)
    wallAwareEstimate: bool = True  # the search's estimate also knows the copper in the way
    negotiatePenalty: float = 6.0
    corridorTileMm: float = 2.0
    corridorOut: float = 3.0     # bundle members pay this much more outside their corridor
    corridorViaMm: float = 4.0   # what a layer change costs a corridor, per member
    againstCost: float = 0.6     # running along the diagonal that is the other layer's main
                                 # direction costs this much more per mm
    pairSkewMm: float = 1.5      # length mismatch allowed in a differential pair that the
                                 # design rules (.kicad_dru skew) say nothing about
    topDiagonal: str = "auto"    # the top layer's main diagonal: "/", "\\" or "auto" (planned)
    corridorShare: float = 0.75  # a corridor tile another group runs through, while it has room
    viaCleanupMult: float = 4.0  # the last cleanup pass prices vias this much higher
    recheck: bool = True         # last: the worst routes searched again on the finished board
                                 # (Router.recheck), kept only when better
    recheckTop: int = 30         # how many of the worst routes that pass tries
    straightenMult: float = 4.0  # the straightening pass prices corners this much higher
    pairStartMm: float = 1.2     # a pair may start this far from the midpoint of its two pads
    joinMm: float = 6.0          # bundle members whose ends are this close share a corridor
    maxGroup: int = 6
    maxExpand: int = 30_000_000
    twoLayerGround: str = "hybrid"  # a two-layer board's GND: "hybrid" = wired pad to pad at rail
                                 # width where it fits (last, never pushing anything), then poured
                                 # on both sides and stitched; "pour" = poured only, pads fanned
                                 # out to it; "wire" = routed as a rail, no pour


# a power rail by name, for boards whose net classes do not say: a voltage (5V, 3V3,
# +3.3v, V1_8, V12) or a rail word (VCC, VDD, VBAT, VBUS, VIN, VSYS), but not the
# control lines named after a rail (VBUS_EN, PWR_FAIL, BAT_DET)
RAIL_NAME = re.compile(r"(^|[_+])(\d+(\.\d+)?V\d*|V\d+(_\d+)?|VCC\w*|VDD\w*|AVDD|DVDD|VBAT|VBUS\w*|"
                       r"VIN|VSYS|VREG|BAT_?P)($|_)", re.I)
# a ground that is no plane (a two-layer board's GND, a second ground such as AGND or
# HVGND) is wired as a rail, not as a thin signal
GROUND_NAME = re.compile(r"(^|[_/+-])(A|D|P|HV|SIG|CHASSIS)?(GND|VSS)[A-Z0-9]*($|[_-])", re.I)
RAIL_CONTROL = re.compile(r"(^|_)(EN|DET|SENSE|SNS|FB|PG|GOOD|OK|FAIL|BUT|KEY|ARM|OFF|ON|INT|CTRL|"
                          r"CC\d?|ID|ADC|MON|SEL)($|_)", re.I)


def mainGround(nets):
    """The board's main ground: GND when it has one, else the ground-named net with the
    most pads (CoreOne's GNDD, TCKB's GNDPWR), else GND."""
    if "GND" in nets:
        return "GND"
    named = [n for n in nets if GROUND_NAME.search(n) and not RAIL_CONTROL.search(n)]
    return max(named, key=lambda n: (len(nets[n]), n), default="GND")


def railByName(net):
    leaf = net.rsplit("/", 1)[-1]
    return bool(RAIL_NAME.search(leaf)) and not RAIL_CONTROL.search(leaf)


def padMinDim(pad):
    minx, miny, maxx, maxy = pad.poly.bounds
    return min(maxx - minx, maxy - miny)


def ipcWidth(amps, k):
    """IPC-2221 external conductor width (mm) for `amps` at k.ampRiseC rise, k.outerUm copper."""
    areaMil2 = (amps / (0.048 * k.ampRiseC ** 0.44)) ** (1 / 0.725)
    return areaMil2 / (k.outerUm / 25.4) * 0.0254 * k.ampMargin


@dataclass
class NetRule:
    width: float
    narrow: float
    clearance: float
    viaDia: float
    viaDrill: float
    cls: str


@dataclass
class Conn:
    cid: int
    net: str
    a: object                 # Pad
    b: object                 # Pad, or None for "to the plane"
    kind: str                 # rf | gnd | pwr | sig
    block: str = ""
    bundle: str = ""
    prefLayer: int = -1       # -1: none
    strict: bool = False      # no vias, pad layer only
    routed: bool = False
    fails: int = 0
    rid: int = 0
    order: float = 0.0
    amps: float = 0.0         # current this connection carries (power flows); 0 = unknown
    corridor: object = None   # (2, tiles, tiles) bool: where its bundle group runs, F and B
    corridorVia: object = None  # (tiles, tiles) bool: where its group's plan changes layer
    groupRank: int = 0        # corridor group, in planning order
    groupPos: int = 0         # position across the group's width
    pairLeader: object = None # set on a pair's second net: the first net's connection
    pairMate: object = None   # both nets of a pair: the other one's connection
    pairTried: bool = False   # the pair was already tried together (see Router.routePair)
    pairNudgeTried: bool = False  # ... and with the designer's copper movable (Router.routePairNudged)
    escapes: object = None    # a pair's reserved escapes (see reserveEscapes)
    deferred: bool = False    # a GND fanout left to the pour unless the pour misses the pad
    layerLock: int = -1       # the only layer this connection may use (-1: any)
    trunk: bool = True        # power: a source-to-consumer run (False: a tap off one)
    input: bool = False       # power coming in off a connector (a flow's source is one)
    viaGapMm: float = -1.0    # a fanout's via-to-pad gap when not fanoutViaGapMm (-1)
    thin: bool = False        # a plane fanout that did not fit at its pad's width: signal width
    soft: bool = False        # wired where it fits, else left to the pour (two-layer GND links)


@dataclass
class Route:
    rid: int
    conn: Conn
    items: list
    nodes: list               # union-find nodes this route joins
    parents: set
    paired: bool = False      # laid together with its differential partner


class EscapeEnd:
    """Where a BGA escape leaves one net of a pair: the pair is routed from here as if it
    were the ball (the escape's own tracks are its items)."""
    def __init__(self, pad, point, layer, items):
        self.ref, self.num, self.net = pad.ref, pad.num, pad.net
        self.center, self.layers, self.items = point, [layer], items
        self.poly = Point(point).buffer(0.01)
        self.smd, self.side, self.pid = True, pad.side, -1


class Router:
    def __init__(self, model, knobs=None, log=print):
        self.m = model
        self.k = knobs or Knobs()
        self.log = log
        self.kernel = native.kernel
        dc = model.classes["Default"].clearance
        self.NL = len(KICAD_LAYERS)
        self.allLayers = tuple(range(self.NL))
        self.sp = Space(model.outline, self.k.grid, self.k.margin, model.edgeClearance, dc, self.NL)
        self.sp.defaultClearance = dc
        self.netId = {n: i + 1 for i, n in enumerate(sorted(model.netClass))}
        self.netName = {i: n for n, i in self.netId.items()}
        # nets the board has; a board of four or more layers with no planes drawn gets a
        # ground plane on its inner layers, a two-layer board has no planes
        # no pour without a board edge to fill to: a board with no outline wires its ground
        self.gnd = mainGround(model.nets)   # the ground the planes, pours and stitching are of
        groundPlane = not model.outlineGuessed and (model.copperLayers >= 4 or self.k.twoLayerGround == "pour")
        # a two-layer board whose ground is wired and then poured over (hybrid)
        self.groundPoured = model.copperLayers < 4 and not model.outlineGuessed and \
            self.k.twoLayerGround == "hybrid" and self.gnd in self.netId
        self.planeNets = (set(model.planes) or ({self.gnd} if groundPlane else set())) & set(self.netId)
        self.hasPowerClasses = any(c in self.k.powerWidth for c in model.netClass.values())
        self.rules = {n: self.ruleFor(n) for n in model.netClass}
        self.routes = {}
        self.nextRid = 1
        self.children = {}
        self.netItems = {}
        self.flowNets = set()      # power nets whose current is planned from flows
        self.txn = None            # what a transaction ripped and laid (begin / rollback)
        self.nudges = 0            # nudges of the designer's copper so far (no snapshot spans one)
        self.flowFloor = {}        # net: the narrowest its current-carrying copper may be (flows)
        self.inputNets = set()     # power nets that come in off a connector (flows)
        self.powerLayers = {}      # plane layer: power nets the design rules let run on it
        self.hist = np.zeros((self.NL, self.sp.H, self.sp.W), np.float32)
        self.stats = {"searches": 0, "searchS": 0.0, "costS": 0.0, "commitS": 0.0,
                      "floodS": 0.0, "apart": 0, "walledIn": 0, "apartWhy": {}}
        self.walledIn = False   # the last search failed and no larger window can do better
        self.corridors = None      # Corridors planner, once the bundle phase starts
        # the stack: inner layers that hold a plane (the board's own zones, else the default
        # stack) stay planes, every other layer carries signals
        planeLayers = getattr(model, "planeLayers", None)
        if planeLayers is None:
            layers = defaultPlaneLayers(self.NL)
            keep = self.k.innerPlanes if self.k.innerPlanes >= 0 else (1 if self.NL == 4 else len(layers))
            layers = layers[:keep]   # the rest carry signals
            planeLayers = {l: {self.gnd} for l in layers}
        self.planeLayers = planeLayers
        self.signalLayers = [l for l in PHYSICAL if l not in planeLayers]   # stack order
        # each signal layer's main direction (corridors.py axis numbering): the outer layers
        # run opposite diagonals, the inner signal layers alternate horizontal and vertical
        # starting along the board's long side; running along the opposite axis costs extra
        self.mainAxis = {F: 3, B: 1}
        minx, miny, maxx, maxy = model.outline.bounds
        axis = 0 if maxx - minx >= maxy - miny else 2
        for l in self.signalLayers:
            if l not in (F, B):
                self.mainAxis[l] = axis
                axis = 2 - axis
        self.asForeign = False     # while True, new track items belong to no net (see trackItem)
        self.entryWide = False     # set by entryLegs: its legs are checked at the full width
        self.pairCrossed = False   # set by layPair: the last centreline would cross the pair
        self.pairLegFail = None    # set by layPair: the centreline end no pad's legs reached
        self.existing = {}         # rid (< 0) -> (net, nodes): copper that was on the board
        self.existingItems = {}    # rid (< 0) -> its items
        self.softPieces = set()    # rids of existing pieces an earlier router run drew
        self.droppedUuids = set()  # board items of soft pieces ripped this run
        self.nudgeAttract = {}     # net -> [(layers, geom)]: the old path a nudged piece is re-laid along
        self.nudged = []           # nets of the designer's copper nudged aside this run
        self.nudgeRefused = set()  # (connection id, pieces) whose nudge did not hold: not tried again
        self.movable = False       # set during a pair search that may pass the designer's copper
        self.allConns = []         # every planned connection (a ripped soft piece's are re-queued)
        self.padsOfRef = {}
        for pad in model.pads:
            self.padsOfRef.setdefault(pad.ref, []).append(pad)
        self.hulls = {}
        self.grids = {}            # ref -> ball grid (pitch, bounds) or None, see gridArray
        # the largest clearance among the classes below the default (see clearDist)
        self.fineClearance = max((c.clearance for c in model.classes.values()
                                  if c.clearance < self.sp.defaultClearance - 1e-9), default=0.0)
        self.courtyardRules = []   # [(courtyard, clearance)] the design rules set inside parts
        self.forcedEnds = (None, None)   # pair ends a BGA escape fixes (see routePair)
        self.fronts = {}           # id(pair lead) -> [(win, mask, layer)]: room kept in front of its escapes
        self.ruleAreas = np.zeros((self.sp.H, self.sp.W), bool)   # cells within any rule area
        # nets the finished board pours on both outer layers (finishBoard): their pads
        # can be left to the pour
        self.outerPourNets = {self.gnd} & self.planeNets
        self.loadFixed()

    # ---- setup ------------------------------------------------------------------------
    def powerClass(self, net):
        """The power width class of a net (a key of Knobs.powerWidth), or None for a signal.
        A net class named Power or Rail says so; on a board without them, a net in the
        default class whose name is a rail's is routed as a Rail."""
        cls = self.m.netClass.get(net, "Default")
        if cls in self.k.powerWidth:
            return cls
        if cls == "Default" and not self.hasPowerClasses and net not in self.planeNets \
                and (railByName(net) or (GROUND_NAME.search(net) and not RAIL_CONTROL.search(net))):
            return "Rail"
        return None

    def signalWidth(self):
        return self.k.signalWidth or self.m.classes["Default"].width

    SIGNAL_NECK_MIN = 0.1   # mm: the thinnest a signal necks to when the board sets no minimum

    def ruleFor(self, net):
        cls = self.m.netClass.get(net, "Default")
        nc = self.m.classes[cls]
        pc = self.powerClass(net)
        sig = self.signalWidth()
        # a signal may neck, within neckMm of a pin narrower than it, down to the board's
        # minimum track width: a 0.4 mm track cannot leave a 0.5 mm pitch QFP's pin straight
        # out at full width without breaking clearance to the next pin, and a person necks
        # it there (TCKB's STM32s, CoreOne's xCORE-200)
        sigNeck = min(sig, max(self.m.minTrack, self.SIGNAL_NECK_MIN))
        if pc:
            # power may neck as far at its pins (fine-pitch regulators); ruleForConn first
            # tries no thinner than the pads, this only when that does not fit (conn.thin)
            w, narrow = max(self.k.powerWidth[pc], nc.width), min(nc.width, sigNeck)
        elif cls == "Default":
            w, narrow = sig, min(nc.width, sigNeck)
        else:
            w = narrow = nc.width
        return NetRule(w, min(narrow, w), nc.clearance, nc.viaDia, nc.viaDrill, cls)

    def ruleForConn(self, conn):
        """Net rule, widened to carry the connection's current (IPC-2221, outer copper) and
        allowed to neck to the size of the pads it lands on."""
        base = self.rules[conn.net]
        if conn.b is None and conn.kind == "gnd" and not conn.thin \
                and conn.net not in self.outerPourNets:
            # a fanout to a supply plane is a short power link: the net's power width, as
            # wide as its pad's narrow side allows (a 0.3 mm pin gets 0.3, not the signal
            # width). Ground fanouts stay thin: there are many of them, in the densest
            # places, and the pour around them carries the current anyway
            pw = base.width if self.powerClass(conn.net) else self.k.powerWidth["Rail"]
            w = max(base.narrow, min(pw, padMinDim(conn.a)))
            return NetRule(w, w, base.clearance, base.viaDia, base.viaDrill, base.cls)
        if conn.soft:
            # a two-layer ground link joins pads the pour may miss; the pour carries the
            # current, so it may be as thin as a signal where rail width does not fit
            w = max(self.m.classes[base.cls].width, base.narrow)
            return NetRule(base.width, min(w, base.width), base.clearance, base.viaDia, base.viaDrill,
                           base.cls) if not conn.thin else NetRule(w, w, base.clearance, base.viaDia,
                                                                  base.viaDrill, base.cls)
        # the net class's track width is the designer's floor: a current only widens it
        classWidth = max(self.m.classes[base.cls].width, base.narrow)
        if conn.amps <= 0:
            if conn.net in self.flowNets:
                # a tap on a planned power net carries nothing (a gate hold, a sense pin):
                # the class width, but a signal's via
                sig = self.m.classes["Default"]
                return NetRule(classWidth, base.narrow, base.clearance, sig.viaDia,
                               sig.viaDrill, base.cls)
            pads = [p for p in (conn.a, conn.b) if p is not None]
            if base.narrow < base.width and pads and not conn.thin:
                # a track (power, or a signal wider than a fine-pitch pin) necks to land on a
                # pad narrower than itself, but not below that pad's own width (a 0.30 mm pin
                # is left on 0.30) where that fits; route() tries the full neck (conn.thin)
                # when it does not
                narrow = min(base.width, max(base.narrow, min(padMinDim(p) for p in pads)))
                return NetRule(base.width, narrow, base.clearance, base.viaDia, base.viaDrill, base.cls)
            return base
        need = ipcWidth(conn.amps, self.k)
        width = max(base.width, need, self.flowFloor.get(conn.net, 0.0))
        pads = [p for p in (conn.a, conn.b) if p is not None]
        padMin = min(padMinDim(p) for p in pads)
        narrow = min(width, max(base.narrow, padMin))
        return NetRule(width, narrow, base.clearance, base.viaDia, base.viaDrill, base.cls)

    def padClearance(self, pad):
        base = self.rules[pad.net].clearance if pad.net else self.sp.defaultClearance
        return max(base, pad.ownClearance)

    def loadFixed(self):
        sp = self.sp
        for pad in self.m.pads:
            nid = self.netId.get(pad.net, HARD) if pad.net else HARD
            # one item per distinct copper shape (padstacks may differ per layer)
            groups = {}
            for l in pad.layers:
                geom = pad.polys.get(l, pad.poly)
                groups.setdefault(geom.wkb, (geom, []))[1].append(l)
            for geom, layers in groups.values():
                it = Item(0, nid, "pad", tuple(layers), geom, self.padClearance(pad),
                          pts=(pad.center,), smd=pad.smd, tag=f"{pad.ref}.{pad.num}")
                it.pad = pad
                sp.add(it)
                self.netItems.setdefault(nid, set()).add(it.iid)
            if pad.smd:
                win, mask = sp.rasterMask(pad.poly)
                i0, j0, i1, j1 = win
                for l in pad.layers:
                    if l in (F, B):
                        sub = sp.smdPad[i0:i1, j0:j1]
                        sub[mask] = nid
        for (x, y, r, hnet, own) in self.m.holes:
            hc = max(self.m.minHoleClearance, own) - self.sp.defaultClearance
            geom = Point(x, y).buffer(r * CIRC, 16)
            hid = self.netId[hnet] if hnet else HARD
            it = Item(0, hid, "hole", self.allLayers, geom, own, pts=((x, y),), drill=2 * r)
            sp.add(it)
            win, mask = sp.rasterMask(geom)
            if mask.size:
                i0, j0, i1, j1 = win
                sp.holeMask[i0:i1, j0:j1] |= mask
            if hc > 0 and hid == HARD:
                win, mask = sp.rasterMask(geom, hc)
                i0, j0, i1, j1 = win
                for l in range(self.NL):
                    sp.occ[l, i0:i1, j0:j1][mask & (sp.occ[l, i0:i1, j0:j1] == 0)] = HARD
                    sp.fixed[l, i0:i1, j0:j1][mask & (sp.fixed[l, i0:i1, j0:j1] == 0)] = HARD
        edge = Item(0, HARD, "edge", self.allLayers, self.m.outline.boundary, 0.0)
        sp.add(edge)
        for shape in self.m.edgeShapes:
            # an outline that does not close still has edges (holes, cut-outs): fixed copper
            # of no net at the edge clearance
            sp.add(Item(0, HARD, "copper", self.allLayers, shape, self.m.edgeClearance, tag="edge"))
        for shape, layers, net in self.m.copper:
            # copper text, logos and shapes: fixed copper every route must clear (a track
            # through a copper-layer label shorts to it)
            nid = self.netId.get(net, HARD) if net else HARD
            it = Item(0, nid, "copper", tuple(layers), shape, self.sp.defaultClearance,
                      tag="drawing")
            sp.add(it)   # not a node of its net's connectivity: routes do not land on it
        self.netTrackKeeps = []   # (layer, win, mask, exempt net ids): keep-outs some nets may cross
        for ko in self.m.keepouts:
            exempt = frozenset(self.netId[n] for n in ko.exempt if n in self.netId)
            it = Item(0, HARD, "keepout", tuple(ko.layers), ko.poly, 0.0,
                      noTracks=ko.noTracks, noVias=ko.noVias, exempt=exempt)
            # keepouts are not copper: index them for exact checks but keep them off occ
            it.iid = sp.nextId
            sp.nextId += 1
            sp.items[it.iid] = it
            sp.index(it, True)
            if ko.noTracks:
                win, mask = sp.rasterMask(ko.poly, 0.25 + self.k.margin)
                i0, j0, i1, j1 = win
                for l in ko.layers:
                    if exempt:
                        self.netTrackKeeps.append((l, win, mask, exempt))
                    else:
                        sp.trackKeep[l, i0:i1, j0:j1] |= mask
            if ko.noVias:
                win, mask = sp.rasterMask(ko.poly, 0.45 + self.k.margin)
                i0, j0, i1, j1 = win
                sp.viaKeep[i0:i1, j0:j1] |= mask
            # stitching stays out of every rule area, whatever it forbids (a "no parts"
            # area over printed artwork is no place for a via either)
            win, mask = sp.rasterMask(ko.poly, 0.45 + self.k.margin)
            if mask.size:
                i0, j0, i1, j1 = win
                self.ruleAreas[i0:i1, j0:j1] |= mask
        self.loadStrategyRasters()
        self.loadPinLanes()

    def findJumpChannels(self):
        """Gaps a signal may cross under a two-pad SMD part (resistor, capacitor): the
        straight line midway between the pads' facing edges, across the pads' common
        width plus a lead-in at each end. A person routes a 0.15 mm track under an 0402
        (0.48 mm between its pads) with 0.165 mm either side: legal at the design
        clearance, but not with the search's safety margin on top, so these channels are
        judged at exact clearance, one grid column wide. Only parts square to the grid:
        a column of cell centres then lies within half a cell of the line."""
        out = []
        for fp in self.m.footprints.values():
            pads = fp.pads
            if len(pads) != 2 or not all(p.smd for p in pads):
                continue
            a, b = pads
            layers = [l for l in a.layers if l in (F, B) and l in b.layers]
            if not layers:
                continue
            (ax, ay), (bx, by) = a.center, b.center
            dx, dy = bx - ax, by - ay
            L = math.hypot(dx, dy)
            if L < 1e-6 or min(abs(dx), abs(dy)) > 1e-3:   # not square to the grid
                continue
            ux, uy = dx / L, dy / L                         # pad to pad
            vx, vy = -uy, ux                                # across the gap
            pa = [((x - ax) * ux + (y - ay) * uy, (x - ax) * vx + (y - ay) * vy) for x, y in a.poly.exterior.coords]
            pb = [((x - ax) * ux + (y - ay) * uy, (x - ax) * vx + (y - ay) * vy) for x, y in b.poly.exterior.coords]
            s1, s2 = max(u for u, _ in pa), min(u for u, _ in pb)
            v0 = max(min(v for _, v in pa), min(v for _, v in pb))
            v1 = min(max(v for _, v in pa), max(v for _, v in pb))
            if s2 - s1 <= 0 or v1 <= v0:
                continue
            uc = (s1 + s2) / 2
            out.append(dict(ref=fp.ref, layers=layers, gap=s2 - s1, nets={a.net, b.net},
                            pads=(a, b), origin=(ax, ay), u=(ux, uy), v=(vx, vy), uc=uc, v0=v0, v1=v1))
        return out

    def jumpMask(self, conn, rule, l, win):
        """Cells of the jump channels this connection may use on layer l, within win."""
        i0, j0, i1, j1 = win
        mask = np.zeros((i1 - i0, j1 - j0), bool)
        if conn.kind != "sig":
            return mask
        for jc in self.jumpChannels:
            if l not in jc["layers"] or conn.net in jc["nets"]:
                continue
            clr = max([rule.clearance] + [self.rules[n].clearance if n in self.rules else self.sp.defaultClearance
                                          for n in jc["nets"]])
            slack = jc["gap"] / 2 - rule.width / 2 - clr
            if slack < 0:
                continue
            ax, ay = jc["origin"]
            (ux, uy), (vx, vy) = jc["u"], jc["v"]
            lead = rule.width / 2 + clr + self.k.margin      # out past the pads' ends
            p = lambda vv: (ax + jc["uc"] * ux + vv * vx, ay + jc["uc"] * uy + vv * vy)
            cwin, cells = self.sp.segMask(p(jc["v0"] - lead), p(jc["v1"] + lead), slack)
            c0, d0 = max(cwin[0], i0), max(cwin[1], j0)
            c1, d1 = min(cwin[2], i1), min(cwin[3], j1)
            if c1 <= c0 or d1 <= d0:
                continue
            mask[c0 - i0:c1 - i0, d0 - j0:d1 - j0] |= cells[c0 - cwin[0]:c1 - cwin[0], d0 - cwin[1]:d1 - cwin[1]]
        return mask

    def rowPinAxis(self, pad, fp):
        """(outward unit vector along the pad's long axis, half its length, its width) for a
        pin of a row part; None for a square pad."""
        c = list(pad.poly.minimum_rotated_rectangle.exterior.coords)[:3]
        sides = [(c[1][0] - c[0][0], c[1][1] - c[0][1]), (c[2][0] - c[1][0], c[2][1] - c[1][1])]
        (lx, ly), (sx, sy) = sorted(sides, key=lambda v: -math.hypot(*v))
        length, width = math.hypot(lx, ly), math.hypot(sx, sy)
        if length < 1.2 * width:
            return None
        u = (lx / length, ly / length)
        if u[0] * (pad.center[0] - fp.pos[0]) + u[1] * (pad.center[1] - fp.pos[1]) < 0:
            u = (-u[0], -u[1])
        return u, length / 2, width

    def finePitchRows(self, pitchMax=0.65):
        """[(ref, pitch)] of the row parts (QFN, QFP, SON, connectors) with 16 or more SMD
        pads at pitchMax or finer."""
        out = []
        for ref, fp in sorted(self.m.footprints.items()):
            pads = [p for p in fp.pads if p.smd]
            if len(pads) < 16 or self.gridArray(ref) is not None:
                continue
            pitch = min((d for i, a in enumerate(pads) for b in pads[i + 1:]
                         for d in (math.dist(a.center, b.center),) if d > 1e-3), default=0.0)
            if 0 < pitch <= pitchMax:
                out.append((ref, pitch))
        return out

    def loadPinLanes(self):
        """The lane straight out of each connected signal pin of a fine-pitch row part,
        pinLaneMm long and a pin wide: other connections pay pinLaneMult there, so a power
        ring or a passing bus does not wall the pins in before their own routes come."""
        sp, k = self.sp, self.k
        self.laneMap = np.zeros((self.NL, sp.H, sp.W), bool)
        self.lanesOf = {}   # id(pad) -> (layer, win, mask)
        if k.pinLaneMult <= 1 or k.pinLaneMm <= 0:
            return
        for ref, _ in self.finePitchRows():
            fp = self.m.footprints[ref]
            for p in fp.pads:
                if not p.smd or not p.net or p.net in self.planeNets or len(self.m.nets.get(p.net, ())) < 2:
                    continue
                ax = self.rowPinAxis(p, fp)
                if ax is None:
                    continue
                u, half, width = ax
                e0 = (p.center[0] + u[0] * half, p.center[1] + u[1] * half)
                e1 = (e0[0] + u[0] * k.pinLaneMm, e0[1] + u[1] * k.pinLaneMm)
                win, mask = sp.rasterMask(LineString([e0, e1]).buffer(width / 2, cap_style=2))
                if not mask.size:
                    continue
                layer = p.layers[0]
                i0, j0, i1, j1 = win
                self.laneMap[layer, i0:i1, j0:j1] |= mask
                self.lanesOf[id(p)] = (layer, win, mask)

    def laneCells(self, conn, l, win):
        """Cells of win on layer l in other pins' lanes (loadPinLanes), or None."""
        i0, j0, i1, j1 = win
        lanes = self.laneMap[l, i0:i1, j0:j1]
        if not lanes.any():
            return None
        lanes = lanes.copy()
        for p in (conn.a, conn.b):
            own = self.lanesOf.get(id(p))
            if own is not None and own[0] == l:
                own_ = np.zeros_like(lanes)
                self.blit(own_, win, own[1], own[2])
                lanes &= ~own_
        return lanes

    def loadStrategyRasters(self):
        """Human conventions as rasters: no foreign track under module/antenna bodies on
        their own side and no via under an antenna (a via under a module is fine wherever
        its pads leave room: designers put them there, and mark the places they do not
        want one with a keep-out zone), keep GND thermal spokes free, and a static
        distance-to-hole field."""
        sp, k = self.sp, self.k
        self.bodyKeep = np.zeros((self.NL, sp.H, sp.W), bool)
        self.bodyViaKeep = np.zeros((sp.H, sp.W), bool)
        self.bodies = []
        self.bodyRasters = []    # (ref, side, win, mask) per body, as self.bodies
        self.pinnedBodies = set()   # refs of modules their own nets may pass under
        for fp in self.m.footprints.values():
            crt = fp.courtyard
            if crt is None or crt.is_empty:
                continue
            antenna = fp.ref.startswith("ANT")
            if antenna:
                body = crt                      # the antenna owns its whole courtyard
            elif crt.area >= k.bodyMinAreaMm2:
                body = crt.buffer(-1.0)         # under a module/connector body
            else:
                continue
            if body.is_empty:
                continue
            self.bodies.append((fp.ref, fp.side, body))
            win, mask = sp.rasterMask(body)
            self.bodyRasters.append((fp.ref, fp.side, win, mask))
            i0, j0, i1, j1 = win
            self.bodyKeep[fp.side, i0:i1, j0:j1] |= mask
            if antenna:
                self.bodyViaKeep[i0:i1, j0:j1] |= mask
            elif any(p.net and p.net not in self.planeNets and body.contains(Point(p.center))
                     for p in self.padsOfRef.get(fp.ref, ())):
                # a module with pins under its body (an LGA module's inner rows, a ball
                # grid): its own nets may run under it, between its pads, the way a
                # designer runs a module's own lines in the lanes between its pad rows
                self.pinnedBodies.add(fp.ref)
        self.jumpChannels = self.findJumpChannels() if k.jumps else []
        self.thermalCost = np.zeros((self.NL, sp.H, sp.W), np.float32)
        for pad in self.m.nets.get(self.gnd, []) if self.gnd in self.planeNets else []:
            if not pad.smd:
                continue
            minx, miny, maxx, maxy = pad.poly.bounds
            cx, cy = pad.center
            reach = 0.7
            for (ax, ay, bx, by) in ((minx - reach, cy - 0.2, maxx + reach, cy + 0.2),
                                     (cx - 0.2, miny - reach, cx + 0.2, maxy + reach)):
                win, mask = sp.rasterMask(box(ax, ay, bx, by).difference(pad.poly))
                if mask.size == 0:
                    continue
                i0, j0, i1, j1 = win
                for l in pad.layers:
                    if l in (F, B):
                        self.thermalCost[l, i0:i1, j0:j1][mask] = k.thermalPenalty
        self.holeDist = (edt(sp.holeMask) * sp.g).astype(np.float32)
        padAll = np.zeros((sp.H, sp.W), bool)
        for pad in self.m.pads:
            if F in pad.layers or B in pad.layers:
                win, mask = sp.rasterMask(pad.poly)
                if mask.size:
                    i0, j0, i1, j1 = win
                    padAll[i0:i1, j0:j1] |= mask
        self.padEdgeDist = (edt(padAll) * sp.g).astype(np.float32)
        # a plane that does not cover the board: cells where a via reaches it
        self.setPlaneFills(self.m.planes)

    def setPlaneFills(self, fills):
        """{net: inner fill of its plane, None for a whole-board plane}: where a via of the
        net reaches its plane (inside the fill, by the via's radius plus clearance)."""
        sp = self.sp
        self.planeCells = {}
        for net, fill in fills.items():
            if fill is None or net not in self.netId:
                continue
            cells = np.zeros((sp.H, sp.W), bool)
            rule = self.rules[net]
            room = fill.buffer(-(rule.viaDia / 2 + rule.clearance))
            win, mask = sp.rasterMask(room) if not room.is_empty else (None, np.zeros(0))
            if mask.size:
                i0, j0, i1, j1 = win
                cells[i0:i1, j0:j1] |= mask
            self.planeCells[net] = cells

    # ---- connectivity ------------------------------------------------------------------
    def nodeOf(self, item):
        if item.kind == "pad":
            return ("pad", item.pad.pid)
        return ("route", item.route)

    def components(self, net):
        """Union-find over pads, routes and the plane of one net."""
        parent = {}

        def find(x):
            parent.setdefault(x, x)
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def union(a, b):
            ra, rb = find(a), find(b)
            if ra != rb:
                parent[ra] = rb

        for pad in self.m.nets.get(net, []):
            find(("pad", pad.pid))
            if net in self.planeNets and not pad.smd and self.onPlane(net, pad.center):
                union(("pad", pad.pid), ("plane", net))
        for r in self.routes.values():
            if r.conn.net != net:
                continue
            for n in r.nodes:
                union(("route", r.rid), n)
        for rid, (n, nodes) in self.existing.items():
            if n == net:
                find(("route", rid))
                for nd in nodes:
                    union(("route", rid), nd)
        return find

    def onPlane(self, net, p):
        """Whether the net's plane has copper under point p."""
        fill = self.m.planes.get(net)
        return fill is None or fill.contains(Point(p))

    def connected(self, conn):
        find = self.components(conn.net)
        tgt = ("plane", conn.net) if conn.b is None else ("pad", conn.b.pid)
        return find(("pad", conn.a.pid)) == find(tgt)

    def componentItems(self, net, root, find):
        nid = self.netId[net]
        out = []
        for iid in self.netItems.get(nid, ()):
            it = self.sp.items[iid]
            if find(self.nodeOf(it)) == root:
                out.append(it)
        return out

    # ---- cost raster -------------------------------------------------------------------
    def clearDist(self, nid, layer, win, clearance, fixedOnly=False, nets=None, need=None):
        """Distance to other nets' copper, for tests of the form `distance >= half width +
        clearance + margin`: copper is stamped for the default clearance, so a search with
        less (a fine-pitch class) keeps the default from ordinary copper and only its own
        from copper of the fine classes. need: the largest distance the caller tests
        against (see Space.foreignDist)."""
        sp = self.sp
        if need is not None and clearance < sp.defaultClearance - 1e-9:
            need += max(sp.defaultClearance - clearance, self.fineClearance - clearance, 0.0)
        d = sp.foreignDist(nid, layer, win, fixedOnly=fixedOnly, nets=nets, need=need,
                           only="coarse" if clearance < sp.defaultClearance - 1e-9 else None)
        if clearance >= sp.defaultClearance - 1e-9:
            return d
        fine = sp.foreignDist(nid, layer, win, fixedOnly=fixedOnly, nets=nets, only="fine", need=need)
        return np.minimum(d - (sp.defaultClearance - clearance),
                          fine - max(self.fineClearance - clearance, 0.0))

    def buildCost(self, conn, rule, win, layers, srcItems, dstItems, negotiate, extraMargin,
                  ownNets=None, ownPads=None):
        sp, k, g = self.sp, self.k, self.k.grid
        nid = self.netId[conn.net]
        nets = tuple(ownNets) if ownNets else (nid,)
        plane = conn.net in self.planeNets
        i0, j0, i1, j1 = win
        h, w = i1 - i0, j1 - j0
        m = k.margin + extraMargin
        rW = rule.width / 2 + rule.clearance + m
        rN = rule.narrow / 2 + rule.clearance + m
        endPads = [it for it in srcItems + dstItems if it.kind == "pad"]
        if ownPads is None:
            ownPads = [it for it in endPads if it.pad is conn.a or it.pad is conn.b]
        # escape zone: close to the pads this connection starts/ends on, body keep-outs
        # do not apply (a pin under a module must get out) and power may neck down
        own = np.zeros((h, w), bool)
        for it in ownPads:
            self.paint(own, win, it)
        padDist = edtNear(own, sp.capCells(max(k.escapeMm, k.escapeViaMm, 0.3))) * g if own.any() \
            else np.full((h, w), 1e3)
        escape = padDist < k.escapeMm
        # a power track necks only to land on a pad narrower than itself
        narrowPads = [it for it in ownPads if it.kind == "pad" and padMinDim(it.pad) < rule.width - 1e-6]
        neckZone = np.zeros((h, w), bool)
        if rule.narrow < rule.width and narrowPads and k.neckMm > 0:
            m2 = np.zeros((h, w), bool)
            for it in narrowPads:
                self.paint(m2, win, it)
            neckZone = edtNear(m2, sp.capCells(k.neckMm)) * g < k.neckMm
        hug = self.hugMasks(conn, rule, win, layers) if conn.kind == "sig" else None
        pair = self.pairBand(conn, rule, win, layers)
        cost = np.empty((len(layers), h, w), np.float32)
        wideOk = np.empty((len(layers), h, w), bool)
        u8 = lambda a: np.ascontiguousarray(a, bool)
        ptr = lambda a: a.ctypes.data if a is not None else None
        neck = neckZone if neckZone.any() else None
        hard = k.thermalHard and not plane
        nearPad = u8(padDist < 0.3) if hard else None
        escape = u8(escape)
        for li, l in enumerate(layers):
            mult = 1.0
            if conn.prefLayer >= 0 and l != conn.prefLayer:
                mult = k.otherLayerMult
            jump = self.jumpMask(conn, rule, l, win) if self.jumpChannels else None
            if jump is not None and jump.any():
                # a jump (a signal passing between a two-pad part's pads) is rare: this layer
                # is built term by term, the way the kernel does it, plus the jump
                cost[li], wideOk[li] = self.jumpLayerCost(conn, rule, l, li, win, nid, nets, negotiate,
                                                          neckZone, escape, padDist, plane, hug, pair,
                                                          jump, rW, rN, m, mult)
                self.nudgeHugCells(conn, l, win, cost[li])
                continue
            dAll = np.ascontiguousarray(self.clearDist(nid, l, win, rule.clearance, nets=nets, need=rW), np.float32)
            # negotiation: routes in the way will be ripped, so width is judged against fixed
            # copper only, and cells open only on that account pay the negotiation penalty
            dFix = np.ascontiguousarray(self.clearDist(nid, l, win, rule.clearance, fixedOnly=True, nets=nets,
                                                       need=rW), np.float32) if negotiate else None
            frontNear = None
            front = np.zeros((h, w), bool)
            for fl, cells in self.frontsIn(win):   # one zone's cells at a time: each is window-sized
                if fl == l:
                    front |= cells
            if front.any():   # a keep-out: the track's edge, not its centre, stays out
                frontNear = u8(edtNear(front, sp.capCells(rule.width / 2 + m)) * g < rule.width / 2 + m)
            inside = None
            if conn.corridor is not None and l in self.corridors.index:
                inside = u8(self.corridors.fine(conn.corridor, self.corridors.index[l], win))
            # body keep-outs: every body on this side, except a pinned module's own nets may
            # run under it (in the lanes between its pad rows) at ownBodyMult
            body = ownBody = None
            if not plane:
                body = u8(self.bodyKeepFor(conn, l, win))
                ownBody = self.bodyKeep[l, i0:i1, j0:j1] & ~body & ~escape.astype(bool)
            thermal = None if plane else self.boardRaster(self.thermalCost, np.float32)[l, i0:i1, j0:j1]
            keep = self.trackKeepFor(nid, l, win)
            # everything a cell's cost is made of, in one pass (see layerCost in astar.c)
            self.kernel.layerCost(
                h, w, dAll.ctypes.data, ptr(dFix), rW, rN, ptr(neck),
                keep.ctypes.data, keep.strides[0], ptr(frontNear),
                ptr(body), w, escape.ctypes.data, ptr(thermal), sp.W, int(hard), ptr(nearPad),
                mult, self.boardRaster(self.hist, np.float32)[l, i0:i1, j0:j1].ctypes.data, sp.W,
                ptr(hug[0][li]) if hug is not None else None, ptr(hug[1][li]) if hug is not None else None,
                k.attractMult, k.hugMult, ptr(pair[0][li]) if pair is not None else None, k.pairMult,
                ptr(inside), k.corridorOut, 1.0 + k.negotiatePenalty, cost[li].ctypes.data, wideOk[li].ctypes.data)
            if ownBody is not None and ownBody.any():
                cl = cost[li]
                cl[ownBody & (cl > 0)] *= k.ownBodyMult
            lanes = None if plane else self.laneCells(conn, l, win)
            if lanes is not None:
                cl = cost[li]
                cl[lanes & (cl > 0)] *= k.pinLaneMult
            self.nudgeHugCells(conn, l, win, cost[li])
        # own pad interiors: always enterable by a track that stays inside the pad
        for it in endPads:
            wwin, mask = self.cachedMask(it, f"inner:{rule.narrow}")
            if mask.size == 0:
                continue
            a0, b0, a1, b1 = wwin
            c0, d0 = max(a0, i0), max(b0, j0)
            c1, d1 = min(a1, i1), min(b1, j1)
            if c1 <= c0 or d1 <= d0:
                continue
            sub = mask[c0 - a0:c1 - a0, d0 - b0:d1 - b0]
            for li, l in enumerate(layers):
                if l in it.layers:
                    view = cost[li, c0 - i0:c1 - i0, d0 - j0:d1 - j0]
                    view[sub & (view < 0)] = 1.0
        # vias
        rv = rule.viaDia / 2
        dAny = self.clearDist(nid, None, win, rule.clearance, fixedOnly=negotiate, nets=nets,
                              need=rv + rule.clearance + m)
        viaok = dAny >= rv + rule.clearance + m
        viaok &= ~sp.viaKeep[i0:i1, j0:j1]
        front = np.zeros((h, w), bool)
        for _, cells in self.frontsIn(win):
            front |= cells
        if front.any():
            viaok &= edtNear(front, sp.capCells(rv + m)) * g >= rv + m
        if not plane:
            viaok &= ~(self.bodyViaKeep[i0:i1, j0:j1] & ~escape)
        # one cell of raster slack: a pad corner can rasterise one cell short
        padGap = rv + 0.03 + g * math.sqrt(2) + extraMargin
        viaok &= sp.maskDist(sp.smdPad, win, pred=lambda a: sp.ownedBy(a, nets), need=padGap) >= padGap
        viaok &= self.viaPadOkIn(win, rv)
        viaok &= self.holeDist[i0:i1, j0:j1] >= rule.viaDrill / 2 + self.m.minHoleToHole + m
        viaGap = rule.viaDrill + self.m.minHoleToHole + m
        viaok &= sp.maskDist(sp.viaAt, win, pred=lambda a: sp.ownedBy(a, nets), need=viaGap) >= viaGap
        viaok = viaok.astype(np.uint8)
        # a bundle member or pair wants its vias at its escapes and planned layer changes
        # (a pair: beside the first net's vias); anywhere else a via costs more (marked 2)
        want = None
        if pair is not None:
            want = (padDist < k.escapeViaMm) | pair[1]
        elif conn.corridorVia is not None:
            want = (padDist < k.escapeViaMm) | self.corridors.fine(conn.corridorVia, None, win)
        if want is not None:
            viaok[(viaok == 1) & ~want] = 2
        if conn.kind == "pwr":
            # another power net's via does not belong beside an input trunk: it costs there
            # what a via costs out of place
            near = self.inputDist(nid, win)
            if near is not None:
                viaok[(viaok == 1) & (near < rule.viaDia / 2 + self.INPUT_VIA_GAP_MM)] = 2
        for (p, r) in getattr(self, "forbidVias", ()):
            ys, xs = sp.cellCenters(win)
            viaok[(xs - p[0]) ** 2 + (ys - p[1]) ** 2 < r * r] = 0
        return cost, viaok, wideOk, None

    def boardRaster(self, a, dtype):
        """`a` as the kernel reads it (by address, a row every board width): refuses an array
        that is laid out any other way rather than let the kernel read the wrong cells."""
        if a.dtype != dtype or not a.flags.c_contiguous or a.shape[-2:] != (self.sp.H, self.sp.W):
            raise TypeError(f"board raster must be C-contiguous {np.dtype(dtype)} (..., {self.sp.H}, {self.sp.W}); "
                            f"got {a.dtype} {a.shape} contiguous={a.flags.c_contiguous}")
        return a

    def jumpLayerCost(self, conn, rule, l, li, win, nid, nets, negotiate, neckZone, escape, padDist, plane,
                      hug, pair, jump, rW, rN, m, mult):
        """One layer's (cost, wideOk) built term by term, for a layer a jump crosses: the
        same terms as the layerCost kernel, plus the jump's cells (open at exact clearance
        between the two pads it passes, at jumpMult)."""
        sp, k, g = self.sp, self.k, self.k.grid
        i0, j0, i1, j1 = win
        h, w = i1 - i0, j1 - j0
        escape = escape.astype(bool)
        dAll = self.clearDist(nid, l, win, rule.clearance, nets=nets)
        wide = dAll >= rW
        ok = wide | (neckZone & (dAll >= rN))
        soft = None
        if negotiate:
            # routes in the way will be ripped: judge width against fixed copper only
            dFix = self.clearDist(nid, l, win, rule.clearance, fixedOnly=True, nets=nets)
            okFix = (dFix >= rW) | (neckZone & (dFix >= rN))
            soft = okFix & ~ok
            ok = okFix
            wide = dFix >= rW
        # the two pads a jump passes are rasterised, so they read up to a cell nearer than
        # they are; anything else must still clear the full rule
        d = dFix if negotiate else dAll
        ok |= jump & (d >= rule.width / 2 + rule.clearance - g)
        ok &= ~self.trackKeepFor(nid, l, win)
        front = np.zeros((h, w), bool)
        for fl, cells in self.frontsIn(win):
            if fl == l:
                front |= cells
        if front.any():   # a keep-out: the track's edge, not its centre, stays out
            ok &= edt(front) * g >= rule.width / 2 + m
        ownBody = None
        if not plane:
            keep = self.bodyKeepFor(conn, l, win)
            ok &= ~(keep & ~escape)
            # under its own module's body (bodyKeepFor lets it in): at a price
            ownBody = self.bodyKeep[l, i0:i1, j0:j1] & ~keep & ~escape
            if k.thermalHard:
                ok &= ~(self.thermalCost[l, i0:i1, j0:j1] > 0) | (padDist < 0.3)
        c = np.full((h, w), mult, np.float32)
        c += self.hist[l, i0:i1, j0:j1]
        if not plane:
            c += self.thermalCost[l, i0:i1, j0:j1]
        if hug is not None:
            own, other = hug
            c[own[li]] *= k.attractMult
            c[other[li] & ~own[li]] *= k.hugMult
        if pair is not None:
            c[pair[0][li]] *= k.pairMult
        if conn.corridor is not None and l in self.corridors.index:
            inside = self.corridors.fine(conn.corridor, self.corridors.index[l], win)
            c[~inside & ~escape] *= k.corridorOut
        if soft is not None:
            c[soft] *= (1.0 + k.negotiatePenalty)
        c[jump] *= k.jumpMult
        if ownBody is not None and ownBody.any():
            c[ownBody] *= k.ownBodyMult
        lanes = None if plane else self.laneCells(conn, l, win)
        if lanes is not None:
            c[lanes] *= k.pinLaneMult
        c[~ok] = -1
        return c, wide

    def nudgeHugCells(self, conn, l, win, cost):
        """Cells near where a nudged piece of the net used to run cost nudgeHug times less
        (in place; blocked cells stay blocked)."""
        old = self.nudgeAttract.get(conn.net)
        if not old:
            return
        sp = self.sp
        i0, j0, i1, j1 = win
        near = np.zeros(cost.shape, bool)
        for lays, geom in old:
            if l not in lays:
                continue
            aw, am = sp.rasterMask(geom, 0.35)
            c0, d0, c1, d1 = max(aw[0], i0), max(aw[1], j0), min(aw[2], i1), min(aw[3], j1)
            if c1 > c0 and d1 > d0:
                near[c0 - i0:c1 - i0, d0 - j0:d1 - j0] |= am[c0 - aw[0]:c1 - aw[0], d0 - aw[1]:d1 - aw[1]]
        cost[near & (cost > 0)] *= self.k.nudgeHug

    def trackKeepFor(self, nid, l, win):
        """Cells of win on layer l that nid's tracks keep out of: the board's track
        keep-outs, plus the rule areas the design rules close to every net but a few."""
        i0, j0, i1, j1 = win
        keep = self.sp.trackKeep[l, i0:i1, j0:j1]
        extra = [(w, m) for kl, w, m, ex in self.netTrackKeeps if kl == l and nid not in ex
                 and w[0] < i1 and w[2] > i0 and w[1] < j1 and w[3] > j0]
        if not extra:
            return keep
        keep = keep.copy()
        for w, m in extra:
            self.blit(keep, win, w, m)
        return keep

    def bodyKeepFor(self, conn, l, win):
        """Cells of win on layer l under a module or antenna body that conn's tracks stay
        out of: every body on that side, except that of a pinned module (pinnedBodies) one
        of conn's own pads belongs to. Tracks of other nets still keep out from under it."""
        i0, j0, i1, j1 = win
        keep = self.bodyKeep[l, i0:i1, j0:j1]
        own = {p.ref for p in (conn.a, conn.b) if p is not None} & self.pinnedBodies
        if not any(ref in own and side == l for ref, side, _, _ in self.bodyRasters):
            return keep
        keep = np.zeros_like(keep)
        for ref, side, wwin, mask in self.bodyRasters:
            if side == l and ref not in own:
                self.blit(keep, win, wwin, mask)
        return keep

    def pairBand(self, conn, rule, win, layers):
        """For a differential pair net whose partner is already routed: cells at the pair
        gap from the partner's tracks (per layer), and cells within reach of its vias.
        Either net may be the one routed second (push and shove can rip either)."""
        lead = conn.pairMate
        if lead is None or not lead.routed or lead.rid not in self.routes:
            return None
        sp, g, k = self.sp, self.k.grid, self.k
        i0, j0, i1, j1 = win
        h, w = i1 - i0, j1 - j0
        items = [sp.items[i] for i in self.routes[lead.rid].items]
        band = np.zeros((len(layers), h, w), bool)
        gap = rule.width / 2 + self.m.classes[rule.cls].pairGap + k.margin
        for li, l in enumerate(layers):
            m = np.zeros((h, w), bool)
            for it in items:
                if it.kind == "track" and l in it.layers:
                    self.paint(m, win, it)
            if m.any():
                d = edt(m, sp.capCells(gap + 2 * g)) * g
                band[li] = (d >= gap) & (d <= gap + 2 * g)
        nearVia = np.zeros((h, w), bool)
        vias = [it for it in items if it.kind == "via"]
        if vias:
            ys, xs = sp.cellCenters(win)
            for v in vias:
                nearVia |= (xs - v.pts[0][0]) ** 2 + (ys - v.pts[0][1]) ** 2 <= 1.5 ** 2
        return band, nearVia

    def hugMasks(self, conn, rule, win, layers):
        """Cells where this track would run exactly one clearance beside existing signal or
        power copper on the same layer: beside its own bundle (own) and beside anything
        else (other). Packing tracks together keeps the space left over in one piece, so
        the ground pour can fill it."""
        sp, g, k = self.sp, self.k.grid, self.k
        i0, j0, i1, j1 = win
        h, w = i1 - i0, j1 - j0
        x0, y0 = sp.toMm(i0, j0)
        x1, y1 = sp.toMm(i1, j1)
        own = np.zeros((len(layers), h, w), bool)
        other = np.zeros((len(layers), h, w), bool)
        nid = self.netId[conn.net]
        plane = {self.netId[n] for n in self.planeNets}
        band = rule.width / 2 + rule.clearance + k.margin
        for li, l in enumerate(layers):
            mOwn = np.zeros((h, w), bool)
            mAll = np.zeros((h, w), bool)
            for it in sp.query([l], (x0, y0, x1, y1)):
                if it.kind != "track" or it.net == nid or it.net in plane:
                    continue
                self.paint(mAll, win, it)
                r = self.routes.get(it.route)
                if conn.bundle and r is not None and r.conn.bundle == conn.bundle:
                    self.paint(mOwn, win, it)
            for mask, out in ((mOwn, own), (mAll, other)):
                if mask.any():
                    d = edt(mask, sp.capCells(band + 2 * g)) * g
                    out[li] = (d >= band) & (d <= band + 2 * g)
        return own, other

    def cachedMask(self, item, key="copper"):
        """(win, mask) raster of an item, computed once: copper shape, or the centreline
        cells a route may land on ("land")."""
        cache = item.__dict__.setdefault("_masks", {})
        if key not in cache:
            sp = self.sp
            if key == "copper" and item.kind == "pad":
                cache[key] = sp.rasterMask(item.geom)
            elif item.kind == "track":
                r = item.width / 2 if key == "copper" else sp.g * 0.75
                cache[key] = sp.segMask(item.pts[0], item.pts[1], r)
            elif item.kind == "via":
                r = item.width / 2 if key == "copper" else sp.g * 0.75
                cache[key] = sp.segMask(item.pts[0], item.pts[0], r)
            elif key.startswith("inner:"):
                inner = item.geom.buffer(-float(key[6:]) / 2 + 1e-3)
                if inner.is_empty:
                    inner = Point(item.pad.center).buffer(sp.g * 0.8)
                cache[key] = sp.rasterMask(inner)
            elif not item.geom.contains(Point(item.pad.center)):
                # a pad with no copper at its centre (a ring around a microphone's sound
                # port): no entry leg pulls the end to the centre, so it must land a little
                # in from the edge, inside KiCad's outline too (ours is rounded outward)
                land = item.geom.buffer(-0.03)
                win, mask = sp.rasterMask(land) if not land.is_empty else (None, np.zeros(0, bool))
                cache[key] = (win, mask) if mask.size and mask.any() else self.cachedMask(item, "copper")
            else:  # land on a pad: anywhere on its copper (the entry leg goes on to the centre)
                cache[key] = self.cachedMask(item, "copper")
        return cache[key]

    @staticmethod
    def blit(arr, win, wwin, mask):
        i0, j0, i1, j1 = win
        if mask.size == 0:
            return
        a0, b0, a1, b1 = wwin
        c0, d0 = max(a0, i0), max(b0, j0)
        c1, d1 = min(a1, i1), min(b1, j1)
        if c1 <= c0 or d1 <= d0:
            return
        arr[c0 - i0:c1 - i0, d0 - j0:d1 - j0] |= mask[c0 - a0:c1 - a0, d0 - b0:d1 - b0]

    def paint(self, arr, win, item, key="copper"):
        wwin, mask = self.cachedMask(item, key)
        self.blit(arr, win, wwin, mask)

    def endpointCells(self, items, layers, win, cost):
        """Window cells where a route may start/end on these items."""
        i0, j0, i1, j1 = win
        h, w = i1 - i0, j1 - j0
        out = np.zeros((len(layers), h, w), bool)
        for it in items:
            for li, l in enumerate(layers):
                if l in it.layers:
                    self.paint(out[li], win, it, "land")
        out &= cost >= 0
        return out

    # ---- search ------------------------------------------------------------------------
    def search(self, conn, layers, winPad, negotiate=False, extraMargin=0.0, viaMm=None):
        sp, k = self.sp, self.k
        rule = self.ruleForConn(conn)
        find = self.components(conn.net)
        rootA = find(("pad", conn.a.pid))
        srcItems = self.componentItems(conn.net, rootA, find)
        toPlane = conn.b is None
        if toPlane:
            rootB = find(("plane", conn.net))
            dstItems = [it for it in self.componentItems(conn.net, rootB, find)]
            ctr = conn.a.center
            bounds = (ctr[0], ctr[1], ctr[0], ctr[1])
        else:
            rootB = find(("pad", conn.b.pid))
            dstItems = self.componentItems(conn.net, rootB, find)
            ax, ay = conn.a.center
            bx, by = conn.b.center
            bounds = (min(ax, bx), min(ay, by), max(ax, bx), max(ay, by))
        if conn.amps > 0:
            # current must not be routed through a thinner tap: land on pads, vias or
            # copper at least as wide as this connection
            ends = {conn.a.ref, conn.b.ref if conn.b is not None else None}

            def okLand(it):
                if it.kind == "pad":
                    return it.pad.ref in ends
                r = self.routes.get(it.route)
                return r is not None and r.conn.amps >= conn.amps - 1e-6
            # nothing of the component qualifies: its own end pad, never a tap (the Ambire
            # signer's BAT_N ran the cell's current through a 0.15 mm sense tap)
            srcItems = [it for it in srcItems if okLand(it)] or self.padItems(conn.a)
            if not toPlane:
                dstItems = [it for it in dstItems if okLand(it)] or self.padItems(conn.b)
        win = sp.winFor(bounds, winPad)
        self.walledIn = False
        t0 = time.perf_counter()
        cost, viaok, wideOk, _ = self.buildCost(conn, rule, win, layers, srcItems, dstItems,
                                                      negotiate, extraMargin)
        if conn.strict:
            viaok[:] = 0
        src = self.endpointCells(srcItems, layers, win, cost)
        dst = self.endpointCells(dstItems, layers, win, cost)
        self.stats["costS"] += time.perf_counter() - t0
        srcIdx = np.flatnonzero(src).astype(np.int32)
        tgt = dst.view(np.uint8)
        tvia = viaok.copy() if toPlane else None
        i0, j0, i1, j1 = win
        if tvia is not None and conn.net in self.planeCells:
            tvia &= self.planeCells[conn.net][i0:i1, j0:j1]
        if tvia is not None and conn.kind == "gnd":
            # a fanout via keeps fanoutViaGapMm of bare board to every pad, its own too,
            # and lands on the side away from the rest of its part
            gap = max(conn.viaGapMm if conn.viaGapMm >= 0 else k.fanoutViaGapMm, k.viaPadFloorMm)
            tvia &= self.padEdgeDist[i0:i1, j0:j1] >= rule.viaDia / 2 + gap + k.grid
            avoid = self.fanoutAvoid(conn.a, win)
            if avoid is not None:
                sub = cost[:, avoid]
                cost[:, avoid] = np.where(sub > 0, sub * k.fanoutInsideMult, sub)
        if not self.joinable(conn, cost, viaok, tvia, srcIdx, dst, win, srcItems, dstItems, self.FLOOD_CELLS):
            return None
        cells, terminalVia = self.runKernel(conn, cost, viaok, wideOk, srcIdx, tgt, tvia, win, layers,
                                            viaMm, toPlane)
        if cells is None:
            # the search ran out although both ends had room: flood them to the end, to know
            # whether a larger window is worth building
            self.joinable(conn, cost, viaok, tvia, srcIdx, dst, win, srcItems, dstItems, 0)
            return None
        return dict(cells=cells, terminalVia=terminalVia, srcItems=srcItems, dstItems=dstItems,
                    rule=rule, win=win)

    # The flood before a search stops here: both ends have room. On 44 recorded searches that
    # then ran out, the smaller end averaged 260k cells: 1.5M catches most of them for at most
    # ~12 ms on a search that does get through (a flooded cell costs ~1/15 of a searched one).
    FLOOD_CELLS = 1_500_000

    def joinable(self, conn, cost, viaok, tvia, srcIdx, dst, win, srcItems, dstItems, maxCells):
        """False when no path can exist in this window: the free cells around the two ends do
        not join up (found by flooding from both ends in turn, far cheaper than a search that
        has to run out of cells). maxCells: stop flooding there and call it joinable (0: flood
        to the end). Sets walledIn when no larger window can help either: one
        end's flood ran out without reaching a window edge that a larger window would move,
        and everything that end may start from is inside this window. What a cell costs can
        differ between windows, whether it is blocked cannot (a larger window only ever
        blocks more of the same cells), so the walled-in end stays walled in."""
        sp = self.sp
        i0, j0, i1, j1 = win
        t0 = time.perf_counter()
        dstIdx = np.flatnonzero(dst).astype(np.int32)
        cost = np.ascontiguousarray(cost)
        visited = ctypes.c_int64(0)
        openSides = (i0 > 0) | (j0 > 0) << 1 | (i1 < sp.H) << 2 | (j1 < sp.W) << 3
        flags = self.kernel.reach(cost.shape[0], cost.shape[1], cost.shape[2], cost.ctypes.data,
                                  viaok.ctypes.data, tvia.ctypes.data if tvia is not None else None,
                                  srcIdx.ctypes.data, len(srcIdx), dstIdx.ctypes.data, len(dstIdx),
                                  int(openSides), ctypes.c_int64(maxCells), ctypes.byref(visited))
        self.stats["floodS"] += time.perf_counter() - t0
        if flags < 0:
            raise MemoryError(f"reach: no memory for a {cost.shape} window")
        if flags & 33:   # met, or cut short
            return True
        self.stats["apart"] += 1

        def within(items, key):
            for it in items:
                a0, b0, a1, b1 = self.cachedMask(it, key)[0]
                if a0 < i0 or b0 < j0 or a1 > i1 or b1 > j1:
                    return False
            return True
        # the room near the connection's own pads has rules of its own (body keep-outs lifted,
        # necks): it is the same in every window only if those pads are whole in this one
        ownPads = [it for it in srcItems + dstItems if it.kind == "pad" and (it.pad is conn.a or it.pad is conn.b)]
        if within(ownPads, "copper"):
            srcWalled = flags & 2 and not flags & 4 and within(srcItems, "land")
            dstWalled = tvia is None and flags & 8 and not flags & 16 and within(dstItems, "land")
            self.walledIn = bool(srcWalled or dstWalled)
            self.stats["walledIn"] += self.walledIn
        # for the log: why a larger window had to be tried (per end: it reached a window edge,
        # or it has copper to start from outside the window)
        why = "walled in" if self.walledIn else \
            f"src {'edge' if flags & 4 else 'ran out' if flags & 2 else 'open'}" \
            f"{'' if within(srcItems, 'land') else '+outside'}, " \
            f"dst {'plane' if tvia is not None else 'edge' if flags & 16 else 'ran out' if flags & 8 else 'open'}" \
            f"{'' if within(dstItems, 'land') else '+outside'}"
        self.stats["apartWhy"][why] = self.stats["apartWhy"].get(why, 0) + 1
        return False

    RING_PADS = 8   # a part with more pads than this is a chip with a ring of pins

    def fanoutAvoid(self, pad, win):
        """Window cells a ground fanout from this pad should stay out of, so its via lands
        where a person puts it: for a small part (passive, transistor) the part's own
        outline, so the via goes on the far side from its other pads; for a chip with a
        ring of pins, the band just outside the ring, where the wiring to its other pins
        arrives, so the via goes inside the ring, under the body. The pad itself is never
        avoided. None for a one-pad part."""
        pads = self.padsOfRef.get(pad.ref, [])
        if len(pads) < 2:
            return None
        if pad.ref not in self.hulls:
            self.hulls[pad.ref] = unary_union([q.poly for q in pads]).convex_hull
        hull = self.hulls[pad.ref]
        area = hull.buffer(self.k.escapeMm).difference(hull) if self.isRingChip(pad) else hull
        geom = area.difference(pad.poly.buffer(self.k.grid))
        i0, j0, i1, j1 = win
        out = np.zeros((i1 - i0, j1 - j0), bool)
        wwin, mask = self.sp.rasterMask(geom)
        self.blit(out, win, wwin, mask)
        return out

    def runKernel(self, conn, cost, viaok, wideOk, srcIdx, tgt, tvia, win, layers, viaMm, toPlane):
        """The A* call; returns (cells, terminalVia) or (None, False)."""
        k = self.k
        Ls, h, w = cost.shape
        vCost = (viaMm if viaMm is not None else k.viaMm) / k.grid
        rows, cols = tgt.any(axis=(0, 2)), tgt.any(axis=(0, 1))   # the targets' bounding box
        ys, xs = (np.flatnonzero(rows), np.flatnonzero(cols)) if rows.any() else (np.array([0]), np.array([0]))
        tx0, tx1, ty0, ty1 = int(xs[0]), int(xs[-1]), int(ys[0]), int(ys[-1])
        maxPath = h * w * 2 + 16
        outPath = np.empty(min(maxPath, 4_000_000), np.int32)
        expanded = ctypes.c_int64(0)
        cost = np.ascontiguousarray(cost)
        # the distance estimate must not exceed what the cheapest cells cost, or the
        # search runs straight past discounted (hugging, pair-following) paths
        cheapest = float(self.kernel.minPositive(cost.ctypes.data, cost.size))   # 0: no cell above 0
        hweight = k.hweight * max(min(1.0, cheapest if cheapest > 0 else 1.0), k.minHeuristic)
        layerDir = self.layerDir(layers) if conn.kind in ("sig", "pwr") else None
        t0 = time.perf_counter()
        left = lowC = None
        if k.wallAwareEstimate and not toPlane:
            # what is left to pay from each 8 x 8 tile, knowing the copper in the way (leftBound
            # in astar.c): the search stops fanning out where the straight line is walled off
            lowC = np.empty((Ls, (h + 7) // 8, (w + 7) // 8), np.float32)
            left = np.empty_like(lowC)
            if not self.kernel.leftBound(Ls, h, w, cost.ctypes.data, viaok.ctypes.data, vCost,
                                         vCost * k.farViaMult, tgt.ctypes.data, lowC.ctypes.data,
                                         left.ctypes.data):
                raise MemoryError(f"leftBound: no memory for a {cost.shape} window")
        n = self.kernel.astarBounded(Ls, h, w, cost.ctypes.data, viaok.ctypes.data, ctypes.c_float(vCost),
                              tgt.ctypes.data, tvia.ctypes.data if tvia is not None else None,
                              srcIdx.ctypes.data, len(srcIdx), ctypes.c_float(k.turn45Mm / k.grid),
                              ctypes.c_float(k.turn90Mm / k.grid),
                              ctypes.c_float(0.0 if toPlane else hweight),
                              tx0, ty0, tx1, ty1, outPath.ctypes.data, len(outPath),
                              ctypes.c_int64(k.maxExpand), ctypes.byref(expanded), None,
                              ctypes.c_float(vCost * k.farViaMult),
                              layerDir.ctypes.data if layerDir is not None else None,
                              left.ctypes.data if left is not None else None,
                              lowC.ctypes.data if lowC is not None else None)
        self.stats["searches"] += 1
        self.stats["searchS"] += time.perf_counter() - t0
        if n <= 0:
            return None, False
        path = outPath[:n].tolist()
        terminalVia = path[-1] == -1
        if terminalVia:
            path = path[:-1]
        cells = []
        for f in path:
            li, rem = divmod(f, h * w)
            i, j = divmod(rem, w)
            cells.append((layers[li], i + win[0], j + win[1], bool(wideOk[li, i, j])))
        return cells, terminalVia

    @staticmethod
    def layerName(l):
        return LAYER_NAMES[l]

    def layerDir(self, layers):
        """Extra cost per unit length along each axis, per search layer: the diagonal that
        is the other outer layer's main direction."""
        out = np.zeros((len(layers), 4), np.float32)
        for li, l in enumerate(layers):
            if l in self.mainAxis:
                out[li, (self.mainAxis[l] + 2) % 4] = self.k.againstCost
        return out

    # ---- geometry ----------------------------------------------------------------------
    def pathToGeometry(self, conn, res):
        """Cells -> runs of vertices per layer + via positions."""
        sp = self.sp
        cells = res["cells"]
        runs, vias = [], []
        cur = [cells[0]]
        for prev, c in zip(cells, cells[1:]):
            if c[0] != prev[0]:
                runs.append(cur)
                vias.append(sp.toMm(c[1], c[2]))
                cur = [c]
            else:
                cur.append(c)
        runs.append(cur)
        out = []
        for run in runs:
            pts, wide = [], []
            for idx, c in enumerate(run):
                p = sp.toMm(c[1], c[2])
                if idx == 0 or idx == len(run) - 1:
                    pts.append(p)
                    wide.append(c[3])
                    continue
                pa, pb = run[idx - 1], run[idx + 1]
                d1 = (c[1] - pa[1], c[2] - pa[2])
                d2 = (pb[1] - c[1], pb[2] - c[2])
                if d1 != d2 or pa[3] != c[3] or pb[3] != c[3]:
                    pts.append(p)
                    wide.append(c[3])
            out.append((run[0][0], pts, wide))
        return out, vias

    def trackItem(self, net, layer, p1, p2, width, clearance, rid):
        r = width / 2 * CIRC
        geom = LineString([p1, p2]).buffer(r, 16) if p1 != p2 else Point(p1).buffer(r, 16)
        # a pair's centreline is checked as nobody's copper: clear of both nets' pads
        nid = -1 if self.asForeign else self.netId[net]
        return Item(0, nid, "track", (layer,), geom, clearance, width=width, pts=(p1, p2), route=rid)

    def viaItem(self, net, p, rule, rid):
        geom = Point(p).buffer(rule.viaDia / 2 * CIRC, 16)
        return Item(0, self.netId[net], "via", self.allLayers, geom, rule.clearance,
                    width=rule.viaDia, pts=(p,), drill=rule.viaDrill, route=rid)

    def check(self, it, ignore=()):
        return self.sp.violations(it.net, it.layers, it.geom, it.clearance, isVia=it.kind == "via",
                                  drill=it.drill, holeToHole=self.m.minHoleToHole,
                                  holeClearance=self.m.minHoleClearance, ignore=ignore,
                                  local=self.courtyardRules)

    def setCourtyardClearances(self, rules):
        """{ref: mm} from the design rules: the clearance inside those parts' courtyards."""
        self.courtyardRules = [(self.m.footprints[ref].courtyard, mm) for ref, mm in rules.items()
                               if ref in self.m.footprints and self.m.footprints[ref].courtyard is not None]

    @staticmethod
    def octilinear(p, q):
        dx, dy = q[0] - p[0], q[1] - p[1]
        if abs(dx) < 1e-6 or abs(dy) < 1e-6:
            return True
        return abs(abs(dx) - abs(dy)) < 1e-6

    @staticmethod
    def legs(p, q):
        """Ways to join p and q octilinearly: a direct segment when p->q is octilinear, else
        the two L shapes (straight then diagonal, diagonal then straight), each given as the
        corner point."""
        dx, dy = q[0] - p[0], q[1] - p[1]
        adx, ady = abs(dx), abs(dy)
        if adx < 1e-6 or ady < 1e-6 or abs(adx - ady) < 1e-6:
            return [None]
        sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        if adx > ady:
            run = adx - ady
            return [(p[0] + sx * run, p[1]), (q[0] - sx * run, q[1])]
        run = ady - adx
        return [(p[0], p[1] + sy * run), (q[0], q[1] - sy * run)]

    JOG_MM = 0.06   # a piece this short between two bends is a jog, not a deliberate run

    @staticmethod
    def foldJogs(pts):
        """A tiny piece between two bends (where two offset runs of a pair meet) folded into
        one corner where its neighbours' lines cross, when that turn is no sharper than a
        right angle. The ends stay where they are."""
        pts = list(pts)
        i = 1
        while i + 2 < len(pts):
            a, b, c, d = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
            if math.dist(b, c) >= Router.JOG_MM:
                i += 1
                continue
            u = (b[0] - a[0], b[1] - a[1])
            v = (d[0] - c[0], d[1] - c[1])
            den = u[0] * v[1] - u[1] * v[0]
            if abs(den) < 1e-12 or (u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v)) < -0.01:
                i += 1
                continue
            t = ((c[0] - a[0]) * v[1] - (c[1] - a[1]) * v[0]) / den
            x = (a[0] + t * u[0], a[1] + t * u[1])
            if t <= 0 or math.dist(x, b) > 2 * Router.JOG_MM or math.dist(x, c) > 2 * Router.JOG_MM \
                    or (x[0] - c[0]) * v[0] + (x[1] - c[1]) * v[1] >= (d[0] - c[0]) * v[0] + (d[1] - c[1]) * v[1]:
                i += 1
                continue
            pts[i:i + 2] = [x]
        return pts

    @staticmethod
    def heading(p, q):
        dx, dy = q[0] - p[0], q[1] - p[1]
        return (0 if abs(dx) < 1e-6 else (1 if dx > 0 else -1),
                0 if abs(dy) < 1e-6 else (1 if dy > 0 else -1))

    @staticmethod
    def sharp(h1, h2):
        """Whether going on along heading h2 after h1 is a turn of more than 90 degrees (an
        acute corner in the copper). Either may be None (no piece there)."""
        return h1 is not None and h2 is not None and h1 != (0, 0) and h2 != (0, 0) \
            and h1[0] * h2[0] + h1[1] * h2[1] < 0

    def segOk(self, conn, layer, p, q, width, rule):
        it = self.trackItem(conn.net, layer, p, q, width, rule.clearance, 0)
        return not self.check(it)

    def conventionsOk(self, conn, layer, pts):
        """Whether a polyline keeps out from under a module or antenna body, as the search
        raster holds a route to and the exact check does not know (but its own pinned
        module's, and within escapeMm of its own pads), and out of other pins' lanes. A shortcut that passes the exact
        check can otherwise cut straight under a module the search went round. (Thermal
        spoke corridors are left out on purpose: shortcuts have always crossed them, and
        holding every route to them made the copper visibly less tidy.)"""
        if conn.net in self.planeNets or len(pts) < 2:
            return True
        sp, g = self.sp, self.k.grid
        own = {p.ref for p in (conn.a, conn.b) if p is not None} & self.pinnedBodies
        pads = [p for p in (conn.a, conn.b) if p is not None and hasattr(p, "poly")]
        ownLanes = [self.lanesOf[id(p)] for p in (conn.a, conn.b) if id(p) in self.lanesOf]
        for a, b in zip(pts, pts[1:]):
            n = max(2, int(math.dist(a, b) / g) + 2)
            xs = np.linspace(a[0], b[0], n)
            ys = np.linspace(a[1], b[1], n)
            ii = np.clip(np.rint((ys - sp.y0) / g).astype(int), 0, sp.H - 1)
            jj = np.clip(np.rint((xs - sp.x0) / g).astype(int), 0, sp.W - 1)
            lane = self.laneMap[layer, ii, jj]
            for l2, (i0, j0, i1, j1), mask in ownLanes:   # its own pins' lanes are its way out
                if l2 == layer and lane.any():
                    inside = (ii >= i0) & (ii < i1) & (jj >= j0) & (jj < j1)
                    lane[inside] &= ~mask[ii[inside] - i0, jj[inside] - j0]
            if lane.any():
                return False   # across other pins' lanes (loadPinLanes), which the search kept out of
            body = self.bodyKeep[layer, ii, jj]
            if not body.any():
                continue
            if own:
                body = self.otherBody(own, layer, ii, jj)
            for k in np.flatnonzero(body):
                d = min((pd.poly.distance(Point(xs[k], ys[k])) for pd in pads), default=1e3)
                if d >= self.k.escapeMm:
                    return False
        return True

    def otherBody(self, own, layer, ii, jj):
        """Of these cells, those under a body on layer that is not one of `own`."""
        out = np.zeros(len(ii), bool)
        for ref, side, (i0, j0, i1, j1), mask in self.bodyRasters:
            if ref in own or side != layer:
                continue
            inside = (ii >= i0) & (ii < i1) & (jj >= j0) & (jj < j1)
            out[inside] |= mask[ii[inside] - i0, jj[inside] - j0]
        return out

    def pathOk(self, conn, layer, pts, width, rule):
        return all(a == b or self.segOk(conn, layer, a, b, width, rule) for a, b in zip(pts, pts[1:]))

    def pullTight(self, conn, layer, pts, wide, rule, before=None, after=None, onTrack=(False, False)):
        """Greedy string pulling with octilinear shortcuts, straight or L-shaped, that pass
        the exact check at the width the segment will have. Only stretches the raster
        planned as necks may narrow. `before`/`after`: the headings the run arrives with
        and leaves in, so a shortcut's corner lands where a bend already is. `onTrack`:
        whether the run's first / last point is a T junction on another track, where the
        piece that meets it must not be shorter than MIN_LEG.

        The exact check knows nothing of the search's conventions, nor of the angle a
        shortcut makes with the pieces round it. When the greedy result turns back by more
        than 90 degrees anywhere (a straight across a U turn's corner meeting the far leg
        at 45 degrees: the lte-tracker v3 board's XIN at U1.20), or cuts under a body the
        search went round (conventionsOk), the run is pulled again with every shortcut
        held to both; otherwise the greedy result stands."""
        out, widths = self.pullTightOnce(conn, layer, pts, wide, rule, before, after, onTrack, False)
        hs = ([before] if before is not None else []) + \
            [self.heading(a, b) for a, b in zip(out, out[1:]) if a != b] + ([after] if after is not None else [])
        if any(self.sharp(h1, h2) for h1, h2 in zip(hs, hs[1:])) or not self.conventionsOk(conn, layer, out):
            out, widths = self.pullTightOnce(conn, layer, pts, wide, rule, before, after, onTrack, True)
        return out, widths

    def pullTightOnce(self, conn, layer, pts, wide, rule, before, after, onTrack, careful):
        def width(a, b, wideHere):
            return rule.width if wideHere else self.pickWidth(conn, layer, a, b, rule)
        if len(pts) <= 2:
            return pts, [width(pts[0], pts[-1], all(wide))]
        out, widths = [pts[0]], []
        kidx = 0
        while kidx < len(pts) - 1:
            nxt, chosen = kidx + 1, None
            incoming = self.heading(out[-2], out[-1]) if len(out) > 1 else before
            for j in range(len(pts) - 1, kidx + 1, -1):
                wideHere = all(wide[kidx:j + 1])
                wj = rule.width if wideHere else rule.narrow
                outgoing = self.heading(pts[j], pts[j + 1]) if j + 1 < len(pts) else after
                cands = []
                for corner in self.legs(pts[kidx], pts[j]):
                    path = [pts[kidx], pts[j]] if corner is None else [pts[kidx], corner, pts[j]]
                    # prefer the L that continues the incoming heading or meets the outgoing one
                    score = (0 if corner is None else 2)
                    if corner is not None and self.heading(path[0], path[1]) == incoming:
                        score -= 1
                    if corner is not None and self.heading(path[1], path[2]) == outgoing:
                        score -= 1
                    cands.append((score, path))
                for _, path in sorted(cands, key=lambda c: c[0]):
                    # careful: a shortcut must not fold back on the piece before it or the
                    # raw piece after it
                    if careful and (self.sharp(incoming, self.heading(path[0], path[1])) or
                                    self.sharp(self.heading(path[-2], path[-1]), outgoing)):
                        continue
                    if kidx == 0 and onTrack[0] and math.dist(path[0], path[1]) < self.MIN_LEG:
                        continue
                    if j == len(pts) - 1 and onTrack[1] and math.dist(path[-2], path[-1]) < self.MIN_LEG:
                        continue
                    if not self.pathOk(conn, layer, path, wj, rule) or \
                            (careful and not self.conventionsOk(conn, layer, path)):
                        continue
                    # a shortcut out of a neck must not carry the neck's width past it
                    if not wideHere and any(width(a, b, False) < rule.width - 1e-6
                                            and not self.inNeck(conn, a, b, rule)
                                            for a, b in zip(path, path[1:])):
                        continue
                    chosen, nxt = (path, wideHere), j
                    break
                if chosen:
                    break
            path, wideHere = chosen if chosen else ([pts[kidx], pts[nxt]], all(wide[kidx:nxt + 1]))
            for a, b in zip(path, path[1:]):
                widths.append(width(a, b, wideHere))
                out.append(b)
            kidx = nxt
        return out, widths

    def pickWidth(self, conn, layer, p, q, rule):
        """Widest that fits: full width, else neck to the nearer end pad's own width."""
        cands = [rule.width]
        if conn.amps > 0 and conn.b is not None:
            mid = ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2)
            pad = min((conn.a, conn.b), key=lambda pd: math.dist(pd.center, mid))
            cands.append(min(rule.width, max(rule.narrow, padMinDim(pad))))
            cands.append(min(rule.width, max(rule.narrow, ipcWidth(conn.amps, self.k) / self.k.ampMargin)))
        for wdt in sorted(set(cands), reverse=True):
            if wdt > rule.narrow and self.segOk(conn, layer, p, q, wdt, rule):
                return wdt
        if self.nearNarrowPad(conn, p, q, rule):
            return rule.narrow
        # no reason to neck here: the width stays, and the route's exact check turns the
        # route down if it does not fit
        return rule.width

    def nearNarrowPad(self, conn, p, q, rule):
        """Whether p-q comes within neckMm of an end pad narrower than the track."""
        seg = LineString([p, q]) if p != q else Point(p)
        return any(pad is not None and padMinDim(pad) < rule.width - 1e-6
                   and seg.distance(pad.poly) < self.k.neckMm + 1e-6 for pad in (conn.a, conn.b))

    def inNeck(self, conn, p, q, rule):
        """Whether all of p-q lies within neckMm of an end pad narrower than the track."""
        return any(pad is not None and padMinDim(pad) < rule.width - 1e-6
                   and pad.poly.distance(Point(p)) < self.k.neckMm + 1e-6
                   and pad.poly.distance(Point(q)) < self.k.neckMm + 1e-6 for pad in (conn.a, conn.b))

    MIN_LEG = 0.1   # mm; KiCad's connectivity ignores a shorter piece at a T junction

    @staticmethod
    def octilinearHits(p, a, b):
        """Points of segment a-b that p reaches along one octilinear leg, nearest first."""
        out = []
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        for hx, hy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            det = hx * (-dy) - hy * (-dx)
            if abs(det) < 1e-9:
                continue
            # p + t*h = a + u*(b-a)
            rx, ry = ax - p[0], ay - p[1]
            t = (rx * (-dy) - ry * (-dx)) / det
            u = (hx * ry - hy * rx) / det
            if t >= 0 and -1e-9 <= u <= 1 + 1e-9:
                out.append((t * math.hypot(hx, hy), (p[0] + t * hx, p[1] + t * hy)))
        out.sort(key=lambda e: e[0])
        return out

    def viaOntoTrack(self, conn, res, runs, rule):
        """A route that ends (or starts) with a via landing on another track of its net,
        off that track's centreline: the via and the piece before it slide onto the
        centreline (KiCad warns about a track that is not centred on a via)."""
        runs = list(runs)
        for end in (-1, 0):
            if len(runs) < 2 or len(runs[end][1]) != 1 or (end == -1 and res["terminalVia"]):
                continue
            lyr, pts1, w1 = runs[end]
            items = res["dstItems"] if end == -1 else res["srcItems"]
            p = pts1[0]
            owner = next((it for it in items if lyr in it.layers and it.kind == "track"
                          and it.geom.buffer(1e-3).contains(Point(p))), None)
            if owner is None:
                continue
            k = -2 if end == -1 else 1
            lyr0, pts0, w0 = runs[k]
            seq = pts0 if end == -1 else pts0[::-1]
            moved = self.slideOnto(conn, lyr0, seq, owner, rule)
            q = moved[-1]
            if q == seq[-1] or not self.viaPadOk(q, rule.viaDia / 2) or self.check(self.viaItem(conn.net, q, rule, 0)):
                continue
            runs[k] = (lyr0, moved if end == -1 else moved[::-1], w0)
            runs[end] = (lyr, [q], w1)
        return runs

    def slideOnto(self, conn, layer, pts, track, rule):
        """A run that ends inside another track's copper but off its centreline (no leg
        long enough fitted) is slid along its own last piece onto that centreline: KiCad
        joins a track end to another track only there. Returns the points (unchanged when
        the slid piece does not fit)."""
        if len(pts) < 2:
            return pts
        p, prev = pts[-1], pts[-2]
        if LineString(track.pts).distance(Point(p)) < 1e-4:
            return pts
        h = self.heading(prev, p)
        best = None
        for d, q in self.octilinearHits(prev, *track.pts):
            if self.heading(prev, q) == h and (best is None or abs(math.dist(prev, q) - math.dist(prev, p))
                                               < abs(math.dist(prev, best) - math.dist(prev, p))):
                best = q
        if best is None or math.dist(prev, best) < 1e-6 or not self.segOk(conn, layer, prev, best, rule.narrow, rule):
            return pts
        return pts[:-1] + [best]

    def entryLegs(self, conn, layer, p, items, rule):
        """Points that take a route end on to the centre of its pad (or the centreline of
        the track / the via it lands on), straight or with one bend, and the item it lands
        on: (points, item). ([], None) when it lands on nothing."""
        for it in items:
            if layer not in it.layers or not it.geom.buffer(1e-3).contains(Point(p)):
                continue
            if it.kind == "pad":
                c = it.pad.center
                if c == p or not it.geom.contains(Point(c)):
                    # already there, or a pad with no copper at its centre (a ring around a
                    # microphone's sound port): the end stays where it landed, on the copper
                    return [], it
                # the last leg along the pad's long axis, as a person draws it, at full
                # width unless the pad is narrower than the track (then at the pad's width,
                # or the narrow width if that does not fit)
                minx, miny, maxx, maxy = it.pad.poly.bounds
                axis = (1, 0) if maxx - minx >= maxy - miny else (0, 1)
                pw = padMinDim(it.pad)
                ew = rule.width if pw >= rule.width - 1e-6 else max(rule.narrow, pw)
                wide = ew >= rule.width - 1e-6
                best = []
                for corner in self.legs(p, c):
                    path = [p, c] if corner is None else [p, corner, c]
                    if not self.pathOk(conn, layer, path, ew, rule) and \
                            (wide or not self.pathOk(conn, layer, path, rule.narrow, rule)):
                        continue
                    h = self.heading(path[-2], path[-1])
                    along = (abs(h[0]), abs(h[1])) == axis
                    if along or not best:
                        best = path[1:]
                    if along:
                        break
                self.entryWide = wide
                return best, it
            if it.kind == "track":
                # on to the centreline with one leg no shorter than KiCad needs; a point
                # already inside the copper may stay where it is
                inside = LineString(it.pts).distance(Point(p)) <= it.width / 2 - 1e-3
                self.entryWide = True
                for d, q in self.octilinearHits(p, *it.pts):
                    if d < self.MIN_LEG:
                        continue
                    if self.segOk(conn, layer, p, q, rule.width, rule):
                        return [q], it
                return [], it if inside else None
            if it.kind == "via":
                q = it.pts[0]
                self.entryWide = True
                if q == p:
                    return [], it
                for corner in self.legs(p, q):
                    path = [p, q] if corner is None else [p, corner, q]
                    if self.pathOk(conn, layer, path, rule.width, rule):
                        return path[1:], it
                return [], it
        return [], None

    SPOKE_COS = math.cos(math.radians(89))   # two tracks leaving a pad closer than this

    def offSpoke(self, conn, layer, pts, widths, rule, owner):
        """A route end on a pad's centre (pts[-1]) whose last leg leaves the centre less than
        90 degrees from a track of the net already there makes a sharp wedge of bare board
        at the pad, as two connections drawn on to one pad from the same side do (the
        lte-tracker v3 board's USB_VDD at Q4.2, +1V1 at C2.1). A person ends the second one
        on the first: the piece before the last leg runs on, in a straight line, until it
        meets that track square on, or else the last leg turns to meet it square on (a
        route that comes straight off a via, the lte-tracker v3 board's USB_DM at U14.4).
        Failing that, a last leg that lies wholly inside the pad is dropped (the end then
        stays on the pad's copper, short of its centre).
        Returns (pts, widths, owner), owner what the end now lands on."""
        if owner is None or owner.kind != "pad" or len(pts) < 2 or widths is None:
            return pts, widths, owner
        c = owner.pad.center
        if math.dist(pts[-1], c) > 1e-4:
            return pts, widths, owner
        nid = self.netId[conn.net]

        def unitv(p, q):
            L = math.dist(p, q)
            return ((q[0] - p[0]) / L, (q[1] - p[1]) / L) if L > 1e-9 else None
        out = unitv(c, pts[-2])
        if out is None:
            return pts, widths, owner
        sharp = []
        for it in self.sp.query([layer], (c[0] - 1e-3, c[1] - 1e-3, c[0] + 1e-3, c[1] + 1e-3)):
            if it.kind != "track" or it.net != nid or layer not in it.layers:
                continue
            a, b = it.pts
            far = b if math.dist(a, c) < 1e-4 else (a if math.dist(b, c) < 1e-4 else None)
            u = unitv(c, far) if far is not None else None
            if u is not None and out[0] * u[0] + out[1] * u[1] > self.SPOKE_COS:
                sharp.append((it, far, u))
        if not sharp:
            return pts, widths, owner
        P, prev = pts[-2], (pts[-3] if len(pts) >= 3 else None)
        h = unitv(prev, P) if prev is not None else None
        inside = owner.geom.buffer(-1e-3)

        def onSpoke(X, far, u):
            t = (X[0] - c[0]) * u[0] + (X[1] - c[1]) * u[1]
            return 1e-4 < t <= math.dist(c, far) + 1e-6

        def join(extendOnly):
            for it, far, u in sharp:
                cands = []
                # the piece before the last leg runs on to the track, square on
                if extendOnly and h is not None and abs(h[0] * u[0] + h[1] * u[1]) < 1e-6:
                    X = self.lineCross(prev, P, c, far)
                    if X is not None and (X[0] - P[0]) * h[0] + (X[1] - P[1]) * h[1] > 1e-6:
                        cands.append((X, True))
                # or the last leg turns to meet it square on (no shorter than MIN_LEG)
                t = (P[0] - c[0]) * u[0] + (P[1] - c[1]) * u[1]
                X = (c[0] + u[0] * t, c[1] + u[1] * t)
                if not extendOnly and math.dist(P, X) >= self.MIN_LEG and self.octilinear(P, X) and \
                        not self.sharp(self.heading(prev, P) if prev is not None else None, self.heading(P, X)):
                    cands.append((X, False))
                for X, extend in cands:
                    if not onSpoke(X, far, u):
                        continue   # not on that track
                    X = (round(X[0], 6), round(X[1], 6))
                    inPad = inside.contains(Point(X))
                    if conn.amps > 0 and not inPad:
                        continue   # current lands on its own pad, never on a tap (search's okLand)
                    if extend:
                        if self.segOk(conn, layer, prev, X, widths[-2], rule):
                            return pts[:-2] + [X], widths[:-1], (owner if inPad else it)
                    elif self.segOk(conn, layer, P, X, widths[-1], rule):
                        return pts[:-1] + [X], list(widths), (owner if inPad else it)
            return None
        done = join(True)
        if done is not None:
            return done
        # the end left on the pad must have its whole end cap on the pad's copper
        if len(pts) >= 3 and owner.geom.buffer(-widths[-2] / 2).contains(Point(P)):
            return pts[:-1], widths[:-1], owner
        return join(False) or (pts, widths, owner)

    # ---- commit ------------------------------------------------------------------------
    def buildItems(self, conn, res, rid):
        rule = res["rule"]
        runs, _ = self.pathToGeometry(conn, res)
        runs = self.viaOntoTrack(conn, res, runs, rule)
        items = []
        tight = []
        for ri, (layer, pts, wide) in enumerate(runs):
            onTrack = [False, False]
            if ri == 0:
                self.entryWide = False
                e, owner = self.entryLegs(conn, layer, pts[0], res["srcItems"], rule)
                res["srcOwner"] = owner
                onTrack[0] = owner is not None and owner.kind == "track"
                if onTrack[0] and not e:
                    pts = self.slideOnto(conn, layer, pts[::-1], owner, rule)[::-1]
                pts = e[::-1] + pts
                wide = [self.entryWide] * len(e) + wide
            if ri == len(runs) - 1 and not res["terminalVia"]:
                self.entryWide = False
                e, owner = self.entryLegs(conn, layer, pts[-1], res["dstItems"], rule)
                res["dstOwner"] = owner
                onTrack[1] = owner is not None and owner.kind == "track"
                if onTrack[1] and not e:
                    pts = self.slideOnto(conn, layer, pts, owner, rule)
                pts = pts + e
                wide = wide + [self.entryWide] * len(e)
            raw = list(pts)
            pts, widths = self.pullTight(conn, layer, pts, wide, rule, onTrack=onTrack)
            # a pad end whose last leg meets a track of the net already leaving the pad's
            # centre at under 90 degrees: on to that track instead, or stop in the pad
            if ri == len(runs) - 1 and not res["terminalVia"]:
                pts, widths, res["dstOwner"] = self.offSpoke(conn, layer, pts, widths, rule,
                                                             res.get("dstOwner"))
            if ri == 0:
                rp, rw, res["srcOwner"] = self.offSpoke(conn, layer, pts[::-1], widths[::-1], rule,
                                                        res.get("srcOwner"))
                pts, widths = rp[::-1], rw[::-1]
            if os.environ.get("HR_TRACE_NET") == conn.net:
                self.log(f"trace {conn.net} {conn.a.ref}.{conn.a.num}->{conn.b.ref + '.' + conn.b.num if conn.b else 'plane'} "
                         f"layer {layer} run {ri}: raw {raw} -> {pts} widths {widths}")
            tight.append([layer, list(pts), list(widths)])
        self.snapVias(conn, tight, rule, res["terminalVia"])
        for layer, pts, widths in tight:
            for p, q, wdt in zip(pts, pts[1:], widths):
                if p != q:
                    items.append(self.trackItem(conn.net, layer, p, q, wdt, rule.clearance, rid))
        for k in range(len(tight) - 1):
            items.append(self.viaItem(conn.net, tight[k][1][-1], rule, rid))
        if res["terminalVia"]:
            items.append(self.viaItem(conn.net, tight[-1][1][-1], rule, rid))
        return items

    STUB_MM = 0.3   # a track piece this short between a bend and a via is a stub

    @staticmethod
    def lineCross(p1, p2, q1, q2):
        """Where the line through p1, p2 meets the line through q1, q2 (None if parallel)."""
        d1 = (p2[0] - p1[0], p2[1] - p1[1])
        d2 = (q2[0] - q1[0], q2[1] - q1[1])
        det = d1[0] * d2[1] - d1[1] * d2[0]
        if abs(det) < 1e-9:
            return None
        t = ((q1[0] - p1[0]) * d2[1] - (q1[1] - p1[1]) * d2[0]) / det
        return (p1[0] + d1[0] * t, p1[1] + d1[1] * t)

    def snapVias(self, conn, tight, rule, terminalVia):
        """A via a stub away from where its tracks bend is moved onto the bend: to where
        the two layers' track lines meet, or to the stub's far end, whichever keeps every
        piece octilinear and passes the exact checks. tight: [[layer, pts, widths]] per
        layer run, in order; changed in place."""
        STUB = self.STUB_MM
        rv = rule.viaDia / 2

        def viaOk(x):
            return self.viaPadOk(x, rv) and not self.check(self.viaItem(conn.net, x, rule, 0))

        def segsOk(layer, pts, widths):
            return all(a == b or self.segOk(conn, layer, a, b, w, rule) for a, b, w in zip(pts, pts[1:], widths))

        def clean(pts):
            return all(self.octilinear(a, b) and math.dist(a, b) > 1e-6 for a, b in zip(pts, pts[1:]))
        def merge(layer, pts, widths):
            segs = [(a, b, w) for a, b, w in zip(pts, pts[1:], widths) if a != b]
            if not segs:
                return [layer, pts[:1], []]
            return [layer, [segs[0][0]] + [b for _, b, _ in segs], [w for _, _, w in segs]]

        def foldsBack(before, path, after):
            """Whether the link turns more than 90 degrees from the piece it continues from
            (the end of `before`) or into the one it goes on to (the start of `after`)."""
            hs = [self.heading(before[-2], before[-1])] if len(before) >= 2 else []
            hs += [self.heading(a, b) for a, b in zip(path, path[1:]) if a != b]
            hs += [self.heading(after[0], after[1])] if len(after) >= 2 else []
            return any(self.sharp(h1, h2) for h1, h2 in zip(hs, hs[1:]))
        # a hop: down a layer and back up within hopMaxMm, where staying would do. With an
        # inner signal layer a short run can also join two other layers (In2.Cu to F.Cu by
        # way of 0.9 mm of B.Cu, the lte-tracker v3 board's USB_DM_R): through vias join
        # every layer, so the link goes on either end's own layer and one via does
        k = 0
        while k + 2 < len(tight):
            la, A, wa = tight[k]
            lm, Mp, wm = tight[k + 1]
            lc, C, wc = tight[k + 2]
            hop = sum(math.dist(a, b) for a, b in zip(Mp, Mp[1:]))
            if A and C and hop < self.k.hopMaxMm:
                P, Q = A[-1], C[0]
                w = min(wa[-1] if wa else rule.width, wc[0] if wc else rule.width)
                link = None
                for lyr in ((la,) if la == lc else (lc, la)):
                    before = A if lyr == la else [P]
                    after = C if lyr == lc else [Q]
                    for corner in self.legs(P, Q):
                        path = [P, Q] if corner is None else [P, corner, Q]
                        if (P == Q or segsOk(lyr, path, [w] * (len(path) - 1))) \
                                and not foldsBack(before, path, after):
                            link = (lyr, path)
                            break
                    if link is not None:
                        break
                if link is not None:
                    lyr, path = link
                    lw = [w] * (len(path) - 1)
                    if la == lc:
                        tight[k:k + 3] = [merge(la, A + path[1:] + C[1:], list(wa) + lw + list(wc))]
                    elif lyr == lc:
                        tight[k:k + 3] = [[la, A, wa], merge(lc, path + C[1:], lw + list(wc))]
                    else:
                        tight[k:k + 3] = [merge(la, A + path[1:], list(wa) + lw), [lc, C, wc]]
                    continue
            k += 1
        for k in range(len(tight) - 1):
            la, A, wa = tight[k]
            lb, Bp, wb = tight[k + 1]
            if not A or not Bp:
                continue
            V = A[-1]
            cands = []
            if len(A) >= 3 and math.dist(A[-2], V) < STUB:          # stub ends run k
                X = self.lineCross(A[-3], A[-2], V, Bp[1]) if len(Bp) >= 2 else None
                for x in (X, A[-2]):
                    if x is not None:
                        cands.append((x, A[:-2] + [x], wa[:len(A) - 2], [x] + Bp[1:], list(wb)))
            if len(Bp) >= 3 and math.dist(V, Bp[1]) < STUB:         # stub starts run k+1
                X = self.lineCross(A[-2], V, Bp[1], Bp[2]) if len(A) >= 2 else None
                for x in (X, Bp[1]):
                    if x is not None:
                        cands.append((x, A[:-1] + [x], list(wa), [x] + Bp[2:], wb[1:]))
            for x, nA, nwa, nB, nwb in cands:
                # a run that would be left as a bare point was the route's landing on
                # copper there (a track, a pad): the via stays where it lands
                if len(nA) < 2 or len(nB) < 2:
                    continue
                if math.dist(x, V) > 2 * STUB or not clean(nA) or not clean(nB):
                    continue
                if viaOk(x) and segsOk(la, nA, nwa) and segsOk(lb, nB, nwb):
                    tight[k][1:] = [nA, nwa]
                    tight[k + 1][1:] = [nB, nwb]
                    break
        if terminalVia and tight:
            la, A, wa = tight[-1]
            if len(A) >= 3 and math.dist(A[-2], A[-1]) < STUB:
                x = A[-2]
                i, j = self.sp.toCell(*x)
                gap = conn.viaGapMm if conn.viaGapMm >= 0 else self.k.fanoutViaGapMm
                onPlaneOk = conn.net not in self.planeCells or self.planeCells[conn.net][i, j]
                padOk = conn.kind != "gnd" or self.padEdgeDist[i, j] >= rv + gap + self.k.grid
                if onPlaneOk and padOk and viaOk(x):
                    tight[-1][1:] = [A[:-1], wa[:len(A) - 2]]

    def endpointOwners(self, conn, res):
        """Route ids / pad nodes the path starts and ends on."""
        sp = self.sp
        nodes, parents = [], set()
        for cell, pool, owner in ((res["cells"][0], res["srcItems"], res.get("srcOwner")),
                                  (res["cells"][-1], res["dstItems"], res.get("dstOwner"))):
            best = owner   # what the entry legs physically attached to
            if best is None:
                p = Point(sp.toMm(cell[1], cell[2]))
                for it in pool:
                    if cell[0] in it.layers and it.geom.buffer(sp.g).contains(p):
                        best = it
                        if it.kind == "pad":
                            break
            if best is None:
                continue
            nodes.append(self.nodeOf(best))
            if best.kind != "pad":
                parents.add(best.route)
        if res["terminalVia"]:
            nodes.append(("plane", conn.net))
        return nodes, parents

    def commit(self, conn, res, items):
        rid = self.nextRid
        self.nextRid += 1
        for it in items:
            it.route = rid
            self.sp.add(it)
            self.netItems.setdefault(it.net, set()).add(it.iid)
        nodes, parents = self.endpointOwners(conn, res)
        r = Route(rid, conn, [it.iid for it in items], nodes, parents)
        self.routes[rid] = r
        for p in parents:
            self.children.setdefault(p, set()).add(rid)
        conn.routed = True
        conn.rid = rid
        return r

    def rip(self, rid, ripped=None):
        """Remove a route and everything that hangs off it; returns the connections freed.
        A soft piece of existing copper (drawn by an earlier run) can be ripped too: the
        planned connections of its net that it served come back."""
        ripped = [] if ripped is None else ripped
        if rid < 0:
            if self.txn is not None:
                self.txn["lossy"] = True   # the designer's or an earlier run's copper
            return self.ripSoft(rid, ripped)
        r = self.routes.pop(rid, None)
        if r is None:
            return ripped
        if self.txn is not None and rid < self.txn["start"]:
            r.oldItems = [self.sp.items[i] for i in r.items]
            self.txn["ripped"].append(r)
        for iid in r.items:
            it = self.sp.remove(iid)
            self.netItems.get(it.net, set()).discard(iid)
        r.conn.routed = False
        r.conn.rid = 0
        ripped.append(r.conn)
        for c in list(self.children.pop(rid, ())):
            self.rip(c, ripped)
        for p in r.parents:
            self.children.get(p, set()).discard(rid)
        return ripped

    # ---- best state --------------------------------------------------------------------
    def snapshot(self):
        """The routed state as it is now: every route with its items, and the copper that
        was on the board. Cheap (references); restoreSnapshot puts it back exactly."""
        return dict(
            routes={rid: (r, [self.sp.items[i] for i in r.items], set(r.parents))
                    for rid, r in self.routes.items()},
            children={rid: set(c) for rid, c in self.children.items()},
            existing=dict(self.existing),
            existingItems={rid: list(its) for rid, its in self.existingItems.items()},
            softPieces=set(self.softPieces),
            droppedUuids=set(self.droppedUuids),
            nudges=self.nudges)

    def restoreSnapshot(self, snap):
        """Put the routed state of `snap` back: routes made since are removed, routes ripped
        since are laid again with their exact items. Returns (removed, restored) counts, or
        None when the designer's copper was nudged since (that cannot be put back)."""
        if snap["nudges"] != self.nudges:
            return None
        want = snap["routes"]
        removed = restored = 0
        for rid in list(self.routes):
            r = self.routes[rid]
            keep = rid in want and want[rid][0] is r and \
                [self.sp.items.get(i) for i in r.items] == want[rid][1]
            if keep:
                continue
            for iid in r.items:
                it = self.sp.remove(iid)
                self.netItems.get(it.net, set()).discard(iid)
            del self.routes[rid]
            removed += 1
        # existing copper is only ever ripped (soft pieces), never added: lay back what went
        for rid, its in snap["existingItems"].items():
            if rid not in self.existingItems:
                for it in its:
                    it.stamped = []
                    self.sp.add(it)
                    self.netItems.setdefault(it.net, set()).add(it.iid)
        self.existing = dict(snap["existing"])
        self.existingItems = {rid: list(its) for rid, its in snap["existingItems"].items()}
        self.softPieces = set(snap["softPieces"])
        self.droppedUuids = set(snap["droppedUuids"])
        for c in self.allConns:
            c.routed, c.rid = False, 0
        for rid, (r, its, parents) in want.items():
            if rid not in self.routes:
                ids = []
                for it in its:
                    it.stamped = []
                    self.sp.add(it)
                    self.netItems.setdefault(it.net, set()).add(it.iid)
                    ids.append(it.iid)
                r.items = ids
                self.routes[rid] = r
                restored += 1
            r.parents = set(parents)
            r.conn.routed, r.conn.rid = True, rid
        self.children = {rid: set(c) for rid, c in snap["children"].items()}
        return removed, restored

    def openCount(self, conns):
        """How many of conns are not joined, counted per net (one union-find per net)."""
        byNet = {}
        for c in conns:
            byNet.setdefault(c.net, []).append(c)
        n = 0
        for net, cs in byNet.items():
            find = self.components(net)
            for c in cs:
                tgt = ("plane", net) if c.b is None else ("pad", c.b.pid)
                n += find(("pad", c.a.pid)) != find(tgt)
        return n

    def begin(self):
        """Start remembering what is ripped and laid, so it can all be undone (rollback)."""
        self.txn = {"start": self.nextRid, "ripped": [], "lossy": False}

    def commitTxn(self):
        self.txn = None

    def rollback(self):
        """Undo everything since begin(): the routes laid since are ripped and the routes
        ripped since are put back as they were. False (and nothing undone) when copper that
        is not a route of this run was ripped or nudged in the meantime."""
        txn, self.txn = self.txn, None
        if txn is None or txn["lossy"]:
            return False
        for rid in sorted((r for r in self.routes if r >= txn["start"]), reverse=True):
            self.rip(rid)
        for r in txn["ripped"]:
            self.restore(r)
        return True

    # ---- cleanup -----------------------------------------------------------------------
    def routeCost(self, rid):
        r = self.routes[rid]
        items = [self.sp.items[i] for i in r.items]
        length = sum(math.dist(*it.pts) for it in items if it.kind == "track")
        nVia = sum(1 for it in items if it.kind == "via")
        return length + nVia * self.k.viaMm, nVia

    def routeBends(self, rid):
        """Corners in a route: points where two of its track pieces meet at an angle."""
        ends = {}
        for i in self.routes[rid].items:
            it = self.sp.items[i]
            if it.kind != "track":
                continue
            p, q = it.pts
            ends.setdefault((it.layers[0], p), []).append(self.heading(p, q))
            ends.setdefault((it.layers[0], q), []).append(self.heading(q, p))
        return sum(1 for hs in ends.values() if len(hs) == 2 and hs[0] != (-hs[1][0], -hs[1][1]))

    def ripSoft(self, rid, ripped):
        if rid not in self.softPieces:
            return ripped
        net, nodes = self.existing.pop(rid)
        self.softPieces.discard(rid)
        for it in self.existingItems.pop(rid):
            self.sp.remove(it.iid)
            self.netItems.get(it.net, set()).discard(it.iid)
            self.droppedUuids.add(it.uuid)
        pads = {n for n in nodes if n[0] == "pad"}
        for c in self.allConns:
            if c.net == net and c not in ripped and (("pad", c.a.pid) in pads or
                                                     (c.b is not None and ("pad", c.b.pid) in pads)):
                c.routed = False
                ripped.append(c)
        for child in list(self.children.pop(rid, ())):
            self.rip(child, ripped)
        return ripped

    def restore(self, old):
        """Put a ripped leaf route back exactly as it was."""
        ids = []
        for it in old.oldItems:
            it.stamped = []
            self.sp.add(it)
            self.netItems.setdefault(it.net, set()).add(it.iid)
            ids.append(it.iid)
        old.items = ids
        self.routes[old.rid] = old
        for p in old.parents:
            self.children.setdefault(p, set()).add(old.rid)
        old.conn.routed = True
        old.conn.rid = old.rid

    INPUT_VIA_GAP_MM = 1.0   # bare board between an input trunk and another power net's via

    def inputDist(self, nid, win, reach=2.0):
        """Distance (mm) from each cell of win to the nearest copper of an input power net
        other than nid, or None when there is none within reach."""
        ids = [self.netId[n] for n in self.inputNets if self.netId[n] != nid]
        if not ids:
            return None
        sp = self.sp
        i0, j0, i1, j1 = win
        r = int(math.ceil(reach / sp.g))
        I0, J0, I1, J1 = max(i0 - r, 0), max(j0 - r, 0), min(i1 + r, sp.H), min(j1 + r, sp.W)
        near = np.isin(sp.occ[:, I0:I1, J0:J1], ids).any(axis=0)
        if not near.any():
            return None
        # edt gives each cell's distance to the nearest True cell: the input copper itself
        return (edt(near) * sp.g)[i0 - I0:i1 - I0, j0 - J0:j1 - J0]

    def besideInput(self, nid, p, viaDia):
        """Whether a via of net nid at p would sit within INPUT_VIA_GAP_MM of an input trunk."""
        i, j = self.sp.toCell(*p)
        win = (max(i - 1, 0), max(j - 1, 0), min(i + 2, self.sp.H), min(j + 2, self.sp.W))
        d = self.inputDist(nid, win)
        return d is not None and float(d.min()) < viaDia / 2 + self.INPUT_VIA_GAP_MM

    @contextlib.contextmanager
    def unplanned(self, conns):
        """Route these connections free of their bundle's corridor plan: tidying a finished
        board, a person takes the shorter way wherever the plan's corridor ran."""
        saved = [(c, c.corridor, c.corridorVia) for c in conns]
        for c in conns:
            c.corridor = c.corridorVia = None
        try:
            yield
        finally:
            for c, corridor, via in saved:
                c.corridor, c.corridorVia = corridor, via

    def improve(self, rid, layers, winPads, viaMm, straighten=False):
        """Rip a leaf route and search again with everything else in place; keep the new one
        only if it is shorter or uses fewer vias. `straighten`: search with bends priced
        high, and also keep a route with fewer corners that is not longer."""
        r = self.routes.get(rid)
        if r is None or self.children.get(rid) or r.paired:
            return False
        before, viasBefore = self.routeCost(rid)
        bendsBefore = self.routeBends(rid)
        r.oldItems = [self.sp.items[i] for i in r.items]
        self.rip(rid)
        turn = self.k.turn45Mm
        if straighten:
            self.k.turn45Mm = turn * self.k.straightenMult
        try:
            with self.unplanned([r.conn]):
                st, new = self.route(r.conn, layers, winPads, viaMm=viaMm)
        finally:
            self.k.turn45Mm = turn
        if st == "ok" and new is not None:
            after, viasAfter = self.routeCost(new.rid)
            if after < before - 0.3 or viasAfter < viasBefore:
                return True
            if straighten and viasAfter <= viasBefore and after <= before + 0.3 \
                    and self.routeBends(new.rid) < bendsBefore:
                return True
            self.rip(new.rid)
        elif st == "ok" and self.nodesJoined(r):
            # its two pads are joined some other way, and so is everything the route
            # itself was holding together: nothing to put back
            return True
        self.restore(r)
        return False

    def hopBlockers(self, rid):
        """For a route between two pads on one side that leaves that side: the layer it
        belongs on, and the other routes it hops (those with track on that layer over its
        runs on the other layers). None when it is not such a route."""
        r = self.routes.get(rid)
        c = r.conn if r is not None else None
        if c is None or c.b is None or not (c.a.smd and c.b.smd) or c.a.side != c.b.side:
            return None
        home = c.a.side
        items = [self.sp.items[i] for i in r.items]
        # a power net's run on its inner power layer is its trunk, not a hop
        away = [it for it in items if it.kind == "track" and it.layers[0] != home
                and it.layers[0] not in self.powerLayers]
        if not away or not any(it.kind == "via" for it in items):
            return None
        blockers = set()
        for it in away:
            for o in self.sp.query([home], it.geom.bounds):
                if o.kind == "track" and o.route and o.route != rid and o.route in self.routes \
                        and o.geom.intersects(it.geom):
                    blockers.add(o.route)
        return home, blockers

    def subtree(self, rids):
        """These routes and every route hanging off them, parents before children."""
        out, seen = [], set()
        todo = list(rids)
        while todo:
            g = todo.pop(0)
            if g in seen or g not in self.routes:
                continue
            seen.add(g)
            out.append(g)
            todo += sorted(self.children.get(g, ()))
        return out

    def unhop(self, rid, layersOf, winPadsOf, viaMmOf, maxBlockers=2, maxRoutes=10):
        """A person does not hop a signal over a track with two vias when the track can make
        room: rip the hopping route and the routes it hops (with the taps hanging off them),
        lay the hopping one on its own side with no via, then the others again; kept only if
        everything is joined again, with fewer vias and less length (vias priced
        viaCleanupMult times higher). Otherwise all of it is put back as it was."""
        found = self.hopBlockers(rid)
        if not found:
            return False
        home, blockers = found
        if not blockers or len(blockers) > maxBlockers:
            return False
        group = self.subtree([rid] + sorted(blockers))
        if len(group) > maxRoutes or any(self.routes[g].paired for g in group):
            return False
        price = self.k.viaMm * self.k.viaCleanupMult

        def cost(rids):
            total, vias = 0.0, 0
            for g in rids:
                L, n = self.routeCost(g)
                total += L - n * self.k.viaMm + n * price
                vias += n
            return total, vias
        before, viasBefore = cost(group)
        old = [self.routes[g] for g in group]
        for r in old:
            r.oldItems = [self.sp.items[i] for i in r.items]
        for g in group:
            self.rip(g)
        new = []
        ok = True
        for k, r in enumerate(old):
            layers = [home] if k == 0 else layersOf(r.conn)
            with self.unplanned([r.conn]):
                st, nr = self.route(r.conn, layers, winPadsOf(r.conn), viaMm=viaMmOf(r.conn))
            if st != "ok" or (nr is None and (k == 0 or not self.connected(r.conn))):
                ok = False
                break
            if nr is not None:
                new.append(nr.rid)
        if ok:
            after, viasAfter = cost(new)
            if viasAfter < viasBefore and after < before:
                return True
        for g in reversed(new):
            self.rip(g)
        for r in old:
            self.restore(r)
        return False

    def minVias(self, conn):
        """The fewest vias a connection between two pads needs: none when a layer has both
        (through-hole, or two SMD pads on one side), else one."""
        a, b = conn.a, conn.b
        return 0 if set(a.layers) & set(b.layers) else 1

    def badness(self, rid, viaMm=None):
        """How far a route is from the obvious one, in mm of track: each via beyond the
        fewest its pads need priced as the via cleanup prices it (viaMm: the connection's
        own via price, power's being higher), plus the length beyond the straight line
        between its pads. (badness, vias, length)."""
        r = self.routes[rid]
        c = r.conn
        items = [self.sp.items[i] for i in r.items]
        length = sum(math.dist(*it.pts) for it in items if it.kind == "track")
        nVia = sum(1 for it in items if it.kind == "via")
        extra = max(0, nVia - self.minVias(c)) * (viaMm or self.k.viaMm) * self.k.viaCleanupMult
        return extra + max(0.0, length - math.dist(c.a.center, c.b.center)), nVia, length

    def recheck(self, layersOf, winPadsOf, viaMmOf, top=30, maxRoutes=6, only=None):
        """Quality re-check on the finished board, worst routes first: a route with vias
        beyond what its pads need, or far longer than the straight line, is ripped with the
        taps that hang off it and searched again against everything else as it now stands:
        first on its pads' own layer with no via (when one layer has both pads), then on
        every layer with vias priced as the via cleanup prices them; its taps are then laid
        again as usual. Kept only if everything is joined again and the group's badness
        drops; otherwise all of it is put back as it was. Returns [(net, a, b, before,
        after)] for the routes it changed, (vias, length) each. `only`: the route ids to look
        at (default every route)."""
        cands = []
        for rid, r in self.routes.items():
            if only is not None and rid not in only:
                continue
            c = r.conn
            if c.kind not in ("sig", "pwr") or c.b is None or r.paired or not hasattr(c.b, "layers"):
                continue
            bad, nVia, length = self.badness(rid, viaMmOf(c))
            if nVia > self.minVias(c) or length > 1.5 * math.dist(c.a.center, c.b.center) + 1.0:
                cands.append((bad, rid))
        changed = []
        for bad, rid in sorted(cands, reverse=True)[:top]:
            r = self.routes.get(rid)
            if r is None:
                continue
            group = self.subtree([rid])
            if len(group) > maxRoutes or any(self.routes[g].paired for g in group):
                continue
            c = r.conn
            before = sum(self.badness(g, viaMmOf(self.routes[g].conn))[0] for g in group)
            was = self.badness(rid)[1:]
            old = [self.routes[g] for g in group]
            for o in old:
                o.oldItems = [self.sp.items[i] for i in o.items]
            for g in group:
                self.rip(g)
            new, ok = [], True
            for k, o in enumerate(old):
                tries = [(layersOf(o.conn), viaMmOf(o.conn))]
                if k == 0:
                    common = [l for l in o.conn.a.layers if l in o.conn.b.layers and l in layersOf(o.conn)]
                    tries = ([([common[0]], None)] if common else []) + \
                        [(layersOf(o.conn), viaMmOf(o.conn) * self.k.viaCleanupMult)]
                st, nr = "fail", None
                for layers, vmm in tries:
                    with self.unplanned([o.conn]):
                        st, nr = self.route(o.conn, layers, winPadsOf(o.conn), viaMm=vmm)
                    if st == "ok":
                        break
                if st != "ok" or (nr is None and not self.connected(o.conn)):
                    ok = False
                    break
                if nr is not None:
                    new.append(nr.rid)
            if ok and all(self.connected(o.conn) for o in old):
                after = sum(self.badness(g, viaMmOf(self.routes[g].conn))[0] for g in new)
                if after < before - 0.3:
                    nr = self.routes.get(c.rid)
                    now = self.badness(c.rid)[1:] if nr is not None else (0, 0.0)
                    changed.append((c.net, f"{c.a.ref}.{c.a.num}", f"{c.b.ref}.{c.b.num}", was, now))
                    continue
            for g in reversed(new):
                self.rip(g)
            for o in old:
                self.restore(o)
        return changed

    def nodesJoined(self, r):
        """Whether the nodes a (ripped) route joined are still in one component."""
        find = self.components(r.conn.net)
        roots = {find(n) for n in r.nodes}
        return len(roots) <= 1

    def audit(self, log, phase):
        """Track ends that touch nothing of their net, or only routes this route does not
        record as parents (so a rip could strand it): bookkeeping errors."""
        bad = 0
        for rid, r in self.routes.items():
            own = set(r.items)
            for i in r.items:
                it = self.sp.items[i]
                if it.kind != "track":
                    continue
                for p in it.pts:
                    touching = [o for o in self.sp.query(it.layers, (p[0], p[1], p[0], p[1]))
                                if o.iid != it.iid and o.net == it.net and o.kind in ("pad", "track", "via")
                                and o.geom.buffer(1e-3).contains(Point(p))]
                    where = f"{r.conn.net} route {rid} ({r.conn.a.ref}.{r.conn.a.num}->" \
                            f"{r.conn.b.ref + '.' + r.conn.b.num if r.conn.b else 'plane'}) end {p} layer {it.layers[0]}"
                    if not touching:
                        bad += 1
                        log(f"audit {phase}: {where} touches nothing")
                    elif not any((o.kind == "pad" and self.nodeOf(o) in r.nodes) or o.iid in own
                                 or o.route in r.parents for o in touching):
                        bad += 1
                        log(f"audit {phase}: {where} touches only {sorted({(o.kind, o.route, o.tag) for o in touching})}; "
                            f"nodes {r.nodes} parents {sorted(r.parents)}")
        # and copper of this run that breaks clearance to another net's (each pair once)
        seen = set()
        for rid, r in self.routes.items():
            for i in r.items:
                it = self.sp.items[i]
                if it.kind not in ("track", "via"):
                    continue
                for o in self.check(it, ignore={i}):
                    if o.kind not in ("track", "via") or (o.iid, i) in seen:
                        continue
                    seen.add((i, o.iid))
                    bad += 1
                    if bad <= 20:
                        owner = self.routes.get(o.route)
                        log(f"audit {phase}: clash {r.conn.net} {it.kind} {it.layers} {it.pts} (route {rid}, "
                            f"tag {it.tag!r}) with {self.netName.get(o.net, o.net)} {o.kind} {o.pts} (route {o.route}"
                            f"{', ' + owner.conn.net if owner else ''}, tag {o.tag!r})")
        return bad

    # ---- copper already on the board ----------------------------------------------------------
    def keepTracksOut(self, poly, layer):
        """Keep every track off poly on one layer (as a keep-out zone does); returns what
        dropKeep() needs to undo it."""
        sp = self.sp
        it = Item(0, HARD, "keepout", (layer,), poly, 0.0, noTracks=True)
        it.iid = sp.nextId
        sp.nextId += 1
        sp.items[it.iid] = it
        sp.index(it, True)
        win, mask = sp.rasterMask(poly, 0.25 + self.k.margin)
        i0, j0, i1, j1 = win
        before = sp.trackKeep[layer, i0:i1, j0:j1].copy()
        sp.trackKeep[layer, i0:i1, j0:j1] |= mask
        return it, layer, win, before

    def dropKeep(self, keep):
        it, layer, (i0, j0, i1, j1), before = keep
        self.sp.index(it, False)
        self.sp.items.pop(it.iid, None)
        self.sp.trackKeep[layer, i0:i1, j0:j1] = before

    TOUCH_MM = 0.002   # copper overlapping less than this only touches

    def loadExisting(self, tracks, vias, soft=frozenset()):
        """Tracks [(net, layer, p1, p2, width, uuid)] and vias [(net, p, dia, drill, uuid)]
        already on the board, as fixed copper: nothing may cross them, negotiation never
        rips them, and routes of their net may join them. Each connected piece of it is a
        pseudo-route (negative id) that joins the pads it touches, and the plane when it
        holds a via. Items whose uuid is in `soft` were drawn by an earlier run of the
        router: they form pieces of their own that negotiation may rip like a route (and
        the connections they served are routed again)."""
        items = []
        for t in tracks:
            net, layer, p1, p2, w = t[:5]
            nid = self.netId.get(net, HARD)
            r = w / 2 * CIRC
            geom = LineString([p1, p2]).buffer(r, 16) if p1 != p2 else Point(p1).buffer(r, 16)
            cl = self.rules[net].clearance if net in self.rules else self.sp.defaultClearance
            uid = t[5] if len(t) > 5 else None
            items.append(Item(0, nid, "track", (layer,), geom, cl, width=w, pts=(p1, p2),
                              tag="soft" if uid in soft else "existing"))
            items[-1].uuid = uid
        for v in vias:
            net, p, dia, drill = v[:4]
            nid = self.netId.get(net, HARD)
            cl = self.rules[net].clearance if net in self.rules else self.sp.defaultClearance
            uid = v[4] if len(v) > 4 else None
            items.append(Item(0, nid, "via", self.allLayers, Point(p).buffer(dia / 2 * CIRC, 16), cl,
                              width=dia, pts=(p,), drill=drill, tag="soft" if uid in soft else "existing"))
            items[-1].uuid = uid
        for it in items:
            self.sp.add(it)
            self.netItems.setdefault(it.net, set()).add(it.iid)
        parent = {}

        def find(x):
            parent.setdefault(x, x)
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x
        contacts = []
        for it in items:
            find(it.iid)
            if it.net == HARD:
                continue
            # joined the way KiCad joins copper: any overlap on a shared layer, not only a
            # track end inside the other shape (a track whose width covers a pad's edge,
            # a via whose rim overlaps a track). Copper that only touches is not joined;
            # the shrink also takes off the CIRC margin round shapes are drawn with
            core = it.geom.buffer(-self.TOUCH_MM)
            for l in it.layers:
                for o in self.sp.query([l], it.geom.bounds):
                    if o.iid == it.iid or o.net != it.net or l not in o.layers \
                            or not o.geom.intersects(core):
                        continue
                    if o.kind == "pad":
                        parent[find(it.iid)] = find(("pad", o.pad.pid))
                    elif o.tag == it.tag:
                        parent[find(it.iid)] = find(o.iid)
                    elif o.tag in ("existing", "soft"):
                        contacts.append((it.iid, o.iid))   # router copper on the designer's
        clusters = {}
        for it in items:
            clusters.setdefault(find(it.iid), []).append(it)
        pads = {}
        for x in list(parent):
            if isinstance(x, tuple):
                pads.setdefault(find(x), []).append(x)
        base = min(self.existing, default=0)   # below the pieces of an earlier call
        for n, (root, members) in enumerate(clusters.items(), 1):
            rid = base - n
            net = self.netName.get(members[0].net)
            nodes = list(pads.get(root, []))
            if net in self.planeNets and any(m.kind == "via" and self.onPlane(net, m.pts[0]) for m in members):
                nodes.append(("plane", net))
            for m in members:
                m.route = rid
            if net is not None:
                self.existing[rid] = (net, nodes)
                self.existingItems[rid] = members
                if members[0].tag == "soft":
                    self.softPieces.add(rid)
        # a piece of router copper touching the designer's joins it (both ways)
        byIid = {it.iid: it for it in items}
        for a, b in contacts:
            ra, rb = byIid[a].route, byIid[b].route
            if ra in self.existing and ("route", rb) not in self.existing[ra][1]:
                self.existing[ra][1].append(("route", rb))
        return len(items)

    def padlessPieces(self):
        """Pieces of existing copper of a net other than the poured ground that touch none
        of their net's pads (a via and a stub left where a part used to be, an orphan
        track): rids. A ground piece without a pad is a stitching via."""
        return [rid for rid, (net, nodes) in self.existing.items()
                if net not in self.outerPourNets and not any(n[0] == "pad" for n in nodes)]

    def blocking(self, it):
        """check(it), less the designer's copper a movable pair attempt may nudge aside."""
        hits = self.check(it)
        if self.movable:
            hits = [o for o in hits if not (o.kind in ("track", "via") and o.route < 0 and self.nudgeable(o.route))]
        return hits

    def nudgeable(self, rid):
        """A piece of the designer's copper the router may nudge aside: a signal's track
        from one pad to another, nothing of the router's hanging off it, not half of a
        differential pair (its partner would be left behind)."""
        if rid >= 0 or rid in self.softPieces or rid not in self.existing or self.children.get(rid):
            return False
        net, nodes = self.existing[rid]
        if net in self.planeNets or net in self.outerPourNets or self.powerClass(net):
            return False
        if any(c.net == net and c.pairMate is not None for c in self.allConns):
            return False
        return len(nodes) == 2 and all(n[0] == "pad" for n in nodes)

    def markMovable(self):
        """With the nudge knob: the designer's pieces that may be nudged are stamped like an
        earlier run's copper (negotiation may pass them at a price) instead of fixed. Call
        after planning (nudgeable needs the planned pairs). Returns how many."""
        n = 0
        for rid in list(self.existingItems):
            if not self.nudgeable(rid):
                continue
            items = self.existingItems[rid]
            for it in items:
                self.sp.remove(it.iid)
                self.netItems.get(it.net, set()).discard(it.iid)
                it.tag, it.stamped = "movable", []
                self.sp.add(it)
                self.netItems.setdefault(it.net, set()).add(it.iid)
            n += 1
        return n

    def nudge(self, pieces, place, log):
        """Make way through the designer's copper the way a person nudges a trace aside.
        The pieces are lifted, place() lays the blocked route(s) (it returns their rids, or
        None), and each piece's connection is laid again with its old path made cheap. The
        nudge holds only if every piece comes back on its own layers, with no more vias and
        within nudgeLenSlack x its length + nudgeLenAddMm; otherwise everything is put back
        as it was. True when it holds."""
        k = self.k
        if self.txn is not None:
            self.txn["lossy"] = True   # the designer's copper moves: no undoing past this
        self.nudges += 1               # nor putting a snapshot back (restoreSnapshot)
        snap = {rid: (*self.existing[rid], list(self.existingItems[rid])) for rid in pieces}
        freed = {}
        for rid in pieces:
            self.softPieces.add(rid)            # lifted like an earlier run's copper
            freed[rid] = self.ripSoft(rid, [])
        placed = place()
        laid, why = [], ""
        ok = placed is not None
        if not ok:
            why = "the blocked route did not lay"
        for rid, (net, nodes, items) in snap.items():
            if not ok:
                break
            old = sum(math.dist(*it.pts) for it in items if it.kind == "track")
            oldVias = sum(1 for it in items if it.kind == "via")
            layers = sorted({l for it in items if it.kind == "track" for l in it.layers})
            self.nudgeAttract[net] = [(it.layers, it.geom) for it in items]
            try:
                for c in freed[rid]:
                    st, _ = self.route(c, layers, (2.0, 6.0))
                    if st != "ok" or not self.connected(c):
                        ok, why = False, f"{net} could not be laid again"
                        break
                    if c.rid in self.routes:
                        laid.append(c.rid)
            finally:
                self.nudgeAttract.pop(net, None)
            if not ok:
                break
            new = [self.sp.items[i] for c in freed[rid] if c.rid in self.routes for i in self.routes[c.rid].items]
            length = sum(math.dist(*it.pts) for it in new if it.kind == "track")
            vias = sum(1 for it in new if it.kind == "via")
            if length > old * k.nudgeLenSlack + k.nudgeLenAddMm or vias > oldVias or \
                    not {l for it in new if it.kind == "track" for l in it.layers} <= set(layers):
                ok, why = False, f"{net} would come back {length:.1f} mm / {vias} vias (was {old:.1f} / {oldVias})"
        if ok:
            self.nudged += [snap[rid][0] for rid in pieces]
            log(f"nudge: {', '.join(snap[rid][0] for rid in pieces)} moved aside")
            return True
        for rid in laid + list(placed or []):
            self.rip(rid)
        for rid, (net, nodes, items) in snap.items():
            for it in items:
                it.stamped = []
                it.route = rid
                self.sp.add(it)
                self.netItems.setdefault(it.net, set()).add(it.iid)
                self.droppedUuids.discard(it.uuid)
            self.existing[rid] = (net, nodes)
            self.existingItems[rid] = items
            self.softPieces.discard(rid)
            for c in freed[rid]:
                c.routed = True
        log(f"nudge: not taken ({why})")
        return False

    def dropExisting(self, rid):
        """Take a piece of existing copper out of the model; returns its board uuids."""
        uuids = set()
        for it in self.existingItems.pop(rid, []):
            self.sp.remove(it.iid)
            self.netItems.get(it.net, set()).discard(it.iid)
            uuids.add(it.uuid)
        self.existing.pop(rid, None)
        return uuids

    # ---- via tidying ---------------------------------------------------------------------
    def swapItems(self, r, old, new):
        """Replace some of a route's items with new ones (all of the route's net)."""
        for it in old:
            self.sp.remove(it.iid)
            self.netItems[it.net].discard(it.iid)
            r.items.remove(it.iid)
        for it in new:
            it.route = r.rid
            self.sp.add(it)
            self.netItems.setdefault(it.net, set()).add(it.iid)
            r.items.append(it.iid)

    def tracksAt(self, r, p, layer, skip=()):
        out = []
        for i in r.items:
            it = self.sp.items[i]
            if it.kind == "track" and layer in it.layers and i not in skip \
                    and any(math.dist(q, p) < 1e-4 for q in it.pts):
                out.append(it)
        return out

    def stubToPad(self, r, via, layer, maxLen):
        """The route's tracks on `layer` from the via to a pad of its net, when they get
        there in at most three pieces without branching and within maxLen mm. Pieces of the
        route that go on inside that pad (the leg on to its centre) belong to the stub too:
        moving the via without them would leave them behind as a spur in the pad. Returns
        (pad, chain, end, inPad), inPad the number of those last pieces."""
        cur, chain, seen, length = via.pts[0], [], set(), 0.0
        for _ in range(3):
            ts = self.tracksAt(r, cur, layer, seen)
            if len(ts) != 1:
                return None
            t = ts[0]
            chain.append(t)
            seen.add(t.iid)
            length += math.dist(*t.pts)
            if length > maxLen:
                return None
            cur = t.pts[1] if math.dist(t.pts[0], cur) < 1e-4 else t.pts[0]
            pad = self.padUnder(r.conn.net, layer, cur)
            if pad is not None:
                inPad = 0
                for _ in range(3):
                    more = self.tracksAt(r, cur, layer, seen)
                    if len(more) != 1:
                        break
                    t = more[0]
                    nxt = t.pts[1] if math.dist(t.pts[0], cur) < 1e-4 else t.pts[0]
                    if self.padUnder(r.conn.net, layer, nxt) is not pad:
                        break
                    chain.append(t)
                    seen.add(t.iid)
                    inPad += 1
                    cur = nxt
                return pad, chain, cur, inPad
        return None

    def tidyVias(self, maxLen=3.0):
        """Vias a short stub away from a pad are moved so the stub leaves the pad's centre
        in a straight line, as a person places them: along the pad's long axis first, then
        any octilinear direction. Routes other routes hang off are left alone, and so is a
        via or stub that other copper of the net touches (moving it would leave that
        copper, or this route, hanging)."""
        moved = 0
        for rid, r in list(self.routes.items()):
            c = r.conn
            if c.kind not in ("sig", "pwr") or c.b is None or self.children.get(rid) or r.paired:
                continue
            rule = self.ruleForConn(c)
            for via in [self.sp.items[i] for i in r.items if self.sp.items[i].kind == "via"]:
                if self.joinedByOthers(via, r):
                    continue
                for layer in (F, B):
                    st = self.stubToPad(r, via, layer, maxLen)
                    if st is None:
                        continue
                    pad, chain, end, inPad = st
                    ctr = pad.center
                    # the leg on to the pad's centre may meet other copper of the net there:
                    # the moved stub ends on the centre too, so that joint stays
                    if any(self.joinedByOthers(t, r, besides=ctr if k >= len(chain) - inPad else None)
                           for k, t in enumerate(chain)):
                        continue
                    v = via.pts[0]
                    if len(chain) == 1 and math.dist(end, ctr) < 1e-4 and self.octilinear(ctr, v):
                        continue
                    # the route carries on from the via on whichever layers it does (the
                    # other outer layer, or an inner signal layer): each of those tails is
                    # drawn again from the moved via on its own layer
                    tails = [(t, l2) for l2 in self.allLayers if l2 != layer for t in self.tracksAt(r, v, l2)]
                    if any(len(self.tracksAt(r, v, l2, {t.iid})) > 1 for t, l2 in tails):
                        continue
                    if any(self.joinedByOthers(t, r) for t, _ in tails):
                        continue
                    # each tail as its chain of up to three unbranched pieces from the via, so
                    # the moved via can join it further along instead of doubling back; the
                    # chain stops before a piece other copper of the net touches
                    tailChains = []
                    for t, l2 in tails:
                        pieces, pts, cur = [t], [v], v
                        while True:
                            last = pieces[-1]
                            nxt = last.pts[1] if math.dist(last.pts[0], cur) < 1e-4 else last.pts[0]
                            pts.append(nxt)
                            cur = nxt
                            more = self.tracksAt(r, cur, l2, {p.iid for p in pieces})
                            if (len(pieces) >= 3 or len(more) != 1 or self.padUnder(c.net, l2, cur) is not None
                                    or self.joinedByOthers(more[0], r)):
                                break
                            pieces.append(more[0])
                        tailChains.append((l2, pieces, pts))
                    oldPieces = len(chain) + sum(len(ps) for _, ps, _ in tailChains)
                    minx, miny, maxx, maxy = pad.poly.bounds
                    axis = ((1, 0), (-1, 0)) if maxx - minx >= maxy - miny else ((0, 1), (0, -1))
                    diag = ((1, 1), (1, -1), (-1, 1), (-1, -1))
                    cross = ((0, 1), (0, -1)) if axis[0] == (1, 0) else ((1, 0), (-1, 0))
                    d0 = math.dist(ctr, v)
                    dists = sorted({round(max(0.3, d0 + dd), 3) for dd in (0, -0.25, 0.25, -0.5, 0.5, 0.75, 1.0)})
                    dists.sort(key=lambda d: abs(d - d0))
                    done = False
                    for h in axis + diag + cross:
                        hl = math.hypot(*h)
                        for d in dists:
                            nv = (ctr[0] + h[0] / hl * d, ctr[1] + h[1] / hl * d)
                            if math.dist(nv, v) < 1e-4 or (c.kind == "pwr" and self.besideInput(
                                    self.netId[c.net], nv, rule.viaDia)) or not self.viaPadOk(nv, rule.viaDia / 2):
                                continue
                            new = [self.viaItem(c.net, nv, rule, rid),
                                   self.trackItem(c.net, layer, ctr, nv, chain[0].width, rule.clearance, rid)]
                            ok = True
                            dropped = []
                            for l2, pieces, pts in tailChains:
                                w = pieces[0].width
                                ign = {via.iid} | {p.iid for p in pieces}
                                found = None
                                for j in range(len(pts) - 1, 0, -1):   # the farthest point first
                                    for corner in self.legs(nv, pts[j]):
                                        path = [nv, pts[j]] if corner is None else [nv, corner, pts[j]]
                                        if all(a == b or not self.check(self.trackItem(c.net, l2, a, b, w, rule.clearance, rid),
                                                                         ignore=ign) for a, b in zip(path, path[1:])):
                                            found = (j, path)
                                            break
                                    if found:
                                        break
                                if found is None:
                                    ok = False
                                    break
                                j, path = found
                                dropped += pieces[:j]
                                new += [self.trackItem(c.net, l2, a, b, w, rule.clearance, rid)
                                        for a, b in zip(path, path[1:]) if a != b]
                            if not ok or len(new) - 1 > oldPieces:
                                continue
                            ignore = {via.iid} | {t.iid for t in chain} | {p.iid for _, ps, _ in tailChains for p in ps}
                            if any(self.check(it, ignore=ignore) for it in new) or self.viaSpacing(new + [
                                    self.sp.items[i] for i in r.items if self.sp.items[i].kind == "via" and i != via.iid]):
                                continue
                            self.swapItems(r, [via] + chain + dropped, new)
                            moved += 1
                            done = True
                            break
                        if done:
                            break
                    if done:
                        break
        return moved

    # ---- differential pairs laid together ------------------------------------------------
    def padItems(self, pad):
        if isinstance(pad, EscapeEnd):
            return pad.items
        nid = self.netId[pad.net]
        return [self.sp.items[i] for i in self.netItems.get(nid, ())
                if self.sp.items[i].kind == "pad" and self.sp.items[i].pad is pad]

    @staticmethod
    def unit(p, q):
        L = math.dist(p, q)
        return ((q[0] - p[0]) / L, (q[1] - p[1]) / L) if L > 1e-9 else (1.0, 0.0)

    @staticmethod
    def offsetPolyline(pts, d):
        """The polyline shifted sideways by d (to the left of its direction for d > 0),
        corners mitred."""
        segs = []
        for p, q in zip(pts, pts[1:]):
            if math.dist(p, q) > 1e-9:
                u = Router.unit(p, q)
                segs.append((p, q, u, (-u[1], u[0])))
        if not segs:
            return [(pts[0][0], pts[0][1])]
        out = [(segs[0][0][0] + segs[0][3][0] * d, segs[0][0][1] + segs[0][3][1] * d)]
        for (p1, q1, u1, n1), (p2, q2, u2, n2) in zip(segs, segs[1:]):
            a = (q1[0] + n1[0] * d, q1[1] + n1[1] * d)
            b = (p2[0] + n2[0] * d, p2[1] + n2[1] * d)
            det = u1[0] * (-u2[1]) - u1[1] * (-u2[0])
            if abs(det) < 1e-9:
                out.append(a)
            else:
                rx, ry = b[0] - a[0], b[1] - a[1]
                t = (rx * (-u2[1]) - ry * (-u2[0])) / det
                out.append((a[0] + u1[0] * t, a[1] + u1[1] * t))
        p, q, u, n = segs[-1]
        out.append((q[0] + n[0] * d, q[1] + n[1] * d))
        return out

    SLOT_MM = 0.8   # how far a slotted pair end runs straight out from its pads
    ESCAPE_PAST_MM = 0.15   # how far past a ball grid's courtyard a pair's escape runs
    ROW_RUN_MM = 4.0        # how far a pair leaving a row of pins runs on straight past them

    def escapeGauge(self, reachMm=1.0):
        """Before routing: per side of each fine-pitch row part (finePitchRows), how many of
        its connected pins have a straight way out: a track as thin as the pin's net may
        neck from the pin's outer end, reachMm past it along the pad's own axis, clear of
        every other net's copper and of other parts' bodies. A side whose pins have no way
        out cannot escape however long the routing runs. [(ref, pitch, {side: (free, total)})]."""
        names = {(0, -1): "north", (1, 0): "east", (0, 1): "south", (-1, 0): "west"}
        out = []
        for ref, pitch in self.finePitchRows():
            fp = self.m.footprints[ref]
            sides = {}
            for p in fp.pads:
                if not p.smd or not p.net or p.net in self.planeNets or len(self.m.nets.get(p.net, ())) < 2:
                    continue
                ax = self.rowPinAxis(p, fp)
                if ax is None:
                    continue   # a square pad (an exposed pad, a corner pin): no row direction
                u, half, _ = ax
                e0 = (p.center[0] + u[0] * half, p.center[1] + u[1] * half)
                e1 = (e0[0] + u[0] * reachMm, e0[1] + u[1] * reachMm)
                layer = p.layers[0]
                rule = self.rules[p.net]
                w = rule.narrow
                lane = LineString([e0, e1]).buffer(w / 2, cap_style=2)
                free = not self.sp.violations(self.netId[p.net], (layer,), lane, rule.clearance,
                                              local=self.courtyardRules)
                if free:
                    win, mask = self.sp.segMask(e0, e1, w / 2)
                    if mask.size:
                        others = np.zeros_like(mask)
                        for bref, side, wwin, bmask in self.bodyRasters:
                            if bref != ref and side == layer:
                                self.blit(others, win, wwin, bmask)
                        free = not (others & mask).any()
                compass = max(names, key=lambda d: d[0] * u[0] + d[1] * u[1])
                n = sides.setdefault(names[compass], [0, 0])
                n[0] += free
                n[1] += 1
            if sides:
                out.append((ref, pitch, {k: tuple(v) for k, v in sides.items()}))
        return out

    def gridArray(self, ref):
        """(pitch, (minx, miny, maxx, maxy)) when the pads of `ref` fill an area as balls do
        (a BGA: square, rectangular like an LPDDR4's 0.65 x 0.8 mm, or an irregular SoC ball
        map), at 1 mm or finer; None for any other part. The pitch is the balls' typical
        distance to their nearest neighbour; a ball grid is 16 or more pads over 4 or more
        rows and columns, most of them with 3 or more neighbours within 1.3 pitches (a pin
        of a row has 2)."""
        if ref not in self.grids:
            out = None
            pads = [p for p in self.padsOfRef.get(ref, ()) if p.smd]
            xs = sorted({round(p.center[0] / 0.05) for p in pads})
            ys = sorted({round(p.center[1] / 0.05) for p in pads})
            # one point per ball: some footprints stack two pads on each (copper and paste)
            c = np.unique(np.round(np.array([p.center for p in pads]).reshape(-1, 2), 4), axis=0)
            if len(c) >= 16 and len(xs) >= 4 and len(ys) >= 4:
                d = np.hypot(c[:, None, 0] - c[None, :, 0], c[:, None, 1] - c[None, :, 1])
                np.fill_diagonal(d, np.inf)
                pitch = float(np.median(d.min(axis=1)))
                if 0 < pitch <= 1.0 and np.mean((d <= 1.3 * pitch).sum(axis=1) >= 3) >= 0.5:
                    out = (pitch, (float(c[:, 0].min()), float(c[:, 1].min()),
                                   float(c[:, 0].max()), float(c[:, 1].max())))
            self.grids[ref] = out
        return self.grids[ref]

    def rowEscape(self, padL, padF, rule):
        """How a pair leaves two neighbouring pins of a row (a connector, a fine-pitch
        chip): both tracks straight out along the pins, past their ends, away from the
        part's body (towards it if that is blocked), before they close up to the pair's
        gap. Same result as pairEscape, or None."""
        if padL.ref != padF.ref or not (padL.smd and padF.smd) or padL.layers != padF.layers \
                or self.gridArray(padL.ref) is not None:
            return None
        axes = []
        for p in (padL, padF):
            minx, miny, maxx, maxy = p.poly.bounds
            w, h = maxx - minx, maxy - miny
            axes.append((1, 0) if w > 1.5 * h else (0, 1) if h > 1.5 * w else None)
        d = self.unit(padL.center, padF.center)
        if axes[0] is None or axes[0] != axes[1] or abs(d[0] * axes[0][0] + d[1] * axes[0][1]) > 0.1 \
                or math.dist(padL.center, padF.center) > 1.0:
            return None
        ax = axes[0]
        fp = self.m.footprints[padL.ref]
        away = 1 if (padL.center[0] - fp.pos[0]) * ax[0] + (padL.center[1] - fp.pos[1]) * ax[1] >= 0 else -1
        minx, miny, maxx, maxy = padL.poly.bounds
        # out past the pads' ends and on in a straight run where the pair has room to
        # meander if it has to make up length (a BGA escape at its other end leaves its
        # inner ball's net longer)
        reach = max(maxx - minx, maxy - miny) / 2 + self.ESCAPE_PAST_MM + self.ROW_RUN_MM
        layer = padL.layers[0]
        for sgn in (away, -away):
            u = (ax[0] * sgn, ax[1] * sgn)
            paths = {p.net: [p.center, (p.center[0] + u[0] * reach, p.center[1] + u[1] * reach)]
                     for p in (padL, padF)}
            items = {n: [self.escapeItem(n, layer, a, b, rule) for a, b in zip(q, q[1:])]
                     for n, q in paths.items()}
            if any(self.blocking(it) for its in items.values() for it in its) \
                    or not self.pairClear(items[padL.net], items[padF.net]):
                continue
            ends = [q[-1] for q in paths.values()]
            return dict(paths=paths, items=items, u=u, layer=layer,
                        mid=((ends[0][0] + ends[1][0]) / 2, (ends[0][1] + ends[1][1]) / 2))
        return None

    def findEscapes(self, lead, follow):
        """The escapes of the ends of a pair that leave a BGA or a row of pins."""
        rule = self.ruleForConn(lead)
        out = []
        for pl in (lead.a, lead.b):
            pf = next((p for p in (follow.a, follow.b) if p is not None and pl is not None and p.ref == pl.ref), None)
            if pf is None:
                continue
            e = self.pairEscape(pl, pf, rule) or self.rowEscape(pl, pf, rule)
            if e is not None:
                out.append(e)
        return out

    def reserveEscapes(self, conns, log):
        """The escape stage, before any pair is routed: every pair's way out of its BGA or
        row of pins goes down now, so a pair routed early cannot cut across the lane a
        neighbouring pair will need. A pair that cannot be laid together hands its escape
        back before its nets are routed one by one."""
        n = 0
        for c in conns:
            if c.pairMate is None or c.pairLeader is not None or c.escapes is not None or c.routed \
                    or self.connected(c) or self.connected(c.pairMate):
                continue
            esc = self.findEscapes(c, c.pairMate)
            for it in (it for e in esc for its in e["items"].values() for it in its):
                self.sp.add(it)
                self.netItems.setdefault(it.net, set()).add(it.iid)
            c.escapes = esc
            n += len(esc)
            # and the room just past them, where the pair has to start: no other net plans
            # through it until the pair has been tried
            rule = self.ruleForConn(c)
            gap = self.m.classes[rule.cls].pairGap
            half = rule.width + gap / 2 + rule.clearance
            # long enough for the stretch without vias and then the pair's two vias, so the
            # pair can change layer in its own room to cross a pair laid before it
            hv = (rule.viaDia + max(rule.clearance, gap)) / 2
            zones = []
            for e in esc:
                (mx, my), (ux, uy) = e["mid"], e["u"]
                L = self.SLOT_MM + 2 * (hv + rule.viaDia)
                poly = Polygon([(mx - uy * half, my + ux * half), (mx + uy * half, my - ux * half),
                                (mx + uy * half + ux * L, my - ux * half + uy * L),
                                (mx - uy * half + ux * L, my + ux * half + uy * L)])
                win, mask = self.sp.rasterMask(poly)
                if mask.size:
                    # on both outer layers (a crossing pair must not run under it either),
                    # and for the exact checks too (a pulled-tight shortcut must not cut in)
                    ko = Item(0, HARD, "keepout", (F, B), poly, 0.0, noTracks=True, noVias=True)
                    ko.iid = self.sp.nextId
                    self.sp.nextId += 1
                    self.sp.items[ko.iid] = ko
                    self.sp.index(ko, True)
                    zones += [(win, mask, F, ko), (win, mask, B, None)]
            if zones:
                self.fronts[id(c)] = zones
        if n:
            log(f"escape stage: {n} pair ends fanned out of their pins before the pairs")

    def escapeOrder(self, conns):
        """The escaped pairs in the order a person lays a bus: the pairs that leave one side
        of a part together turn towards where they are going, and the one on the inside of
        that turn goes first, each next one outside it (a pair laid out of order cuts across
        the way out of the ones beside it). Pairs that escape a BGA are grouped by it."""
        groups = {}
        for c in conns:
            if not c.escapes or c.pairLeader is not None:
                continue
            e = next((e for e in c.escapes if self.gridArray(self.padAt(e).ref) is not None), c.escapes[0])
            groups.setdefault((self.padAt(e).ref, e["u"]), []).append((c, e))
        order = []
        for (ref, u), members in sorted(groups.items(), key=lambda kv: str(kv[0])):
            # which way the group turns: towards the far ends, across the way out
            n = (-u[1], u[0])
            far = [self.farEnd(c, e) for c, e in members]
            turn = sum((f[0] - e["mid"][0]) * n[0] + (f[1] - e["mid"][1]) * n[1] for f, (c, e) in zip(far, members))
            sgn = 1 if turn >= 0 else -1
            members.sort(key=lambda ce: -sgn * (ce[1]["mid"][0] * n[0] + ce[1]["mid"][1] * n[1]))
            order += [c for c, _ in members]
        return order

    def padAt(self, e):
        """The pad an escape starts from."""
        start = next(iter(e["paths"].values()))[0]
        return min(self.m.pads, key=lambda p: math.dist(p.center, start))

    def farEnd(self, c, e):
        """Where a pair goes from an escape: the other end's escape, or its pads' middle."""
        other = [x for x in c.escapes if x is not e]
        if other:
            return other[0]["mid"]
        pads = [p for p in (c.a, c.b) if p is not None and math.dist(p.center, next(iter(e["paths"].values()))[0]) > 1e-6]
        return pads[0].center if pads else e["mid"]

    def dropFronts(self, key=None):
        """Release the room kept in front of one pair's escapes (key: id of its lead), or of
        every pair's."""
        for k in ([key] if key is not None else list(self.fronts)):
            for *_, ko in self.fronts.pop(k, ()):
                if ko is not None:
                    self.sp.index(ko, False)
                    self.sp.items.pop(ko.iid, None)

    def frontsIn(self, win):
        """(layer, cells) in `win` reserved in front of pairs' escapes (see reserveEscapes)."""
        i0, j0, i1, j1 = win
        for zones in self.fronts.values():
            for (a0, b0, a1, b1), mask, layer, _ in zones:
                c0, d0, c1, d1 = max(a0, i0), max(b0, j0), min(a1, i1), min(b1, j1)
                if c1 <= c0 or d1 <= d0:
                    continue
                cells = np.zeros((i1 - i0, j1 - j0), bool)
                cells[c0 - i0:c1 - i0, d0 - j0:d1 - j0] = mask[c0 - a0:c1 - a0, d0 - b0:d1 - b0]
                yield layer, cells

    def escapeItem(self, net, layer, a, b, rule):
        """A piece of a pair's escape, from the pin outwards."""
        it = self.trackItem(net, layer, a, b, rule.width, rule.clearance, 0)
        it.tag = "escape"
        return it

    def gridCourtyards(self):
        """The courtyards of the board's ball grids (a grid without one: its balls' extent
        and half a pitch round it)."""
        out = []
        for ref, fp in self.m.footprints.items():
            grid = self.gridArray(ref)
            if grid is None:
                continue
            pitch, (x0, y0, x1, y1) = grid
            out.append(fp.courtyard if fp.courtyard is not None
                       else box(x0 - pitch / 2, y0 - pitch / 2, x1 + pitch / 2, y1 + pitch / 2))
        return out

    def viaPadOkIn(self, win, rv):
        """Cells of win where a via of radius rv keeps its gap to every pad edge, its own
        net's too: viaPadGapMm outside a ball grid (a fanout via between balls is how a BGA
        is escaped), and the design rules' viaPadFloorMm everywhere."""
        i0, j0, i1, j1 = win
        k = self.k
        d = self.padEdgeDist[i0:i1, j0:j1] - rv - k.grid
        ok = d >= k.viaPadFloorMm
        if k.viaPadGapMm > k.viaPadFloorMm:
            ok &= (d >= k.viaPadGapMm) | self.gridArea()[i0:i1, j0:j1]
        return ok

    def viaPadOk(self, p, rv, floorOnly=False):
        """viaPadOkIn for one via centre (floorOnly: the design rules' floor alone, for a
        via meant to sit in its pad)."""
        i, j = self.sp.toCell(*p)
        if not (0 <= i < self.sp.H and 0 <= j < self.sp.W):
            return False
        if floorOnly:
            return self.padEdgeDist[i, j] - rv - self.k.grid >= self.k.viaPadFloorMm or self.k.viaPadFloorMm <= 0
        return bool(self.viaPadOkIn((i, j, i + 1, j + 1), rv)[0, 0])

    def gridArea(self):
        """Board raster: inside the courtyard of a ball grid."""
        if getattr(self, "_gridArea", None) is None:
            sp = self.sp
            self._gridArea = np.zeros((sp.H, sp.W), bool)
            for crt in self.gridCourtyards():
                win, mask = sp.rasterMask(crt)
                i0, j0, i1, j1 = win
                self._gridArea[i0:i1, j0:j1] |= mask
        return self._gridArea

    def pairEscape(self, padL, padF, rule):
        """How a pair leaves a ball grid when its two balls sit side by side across the
        outer two rings: the outer ball's net runs straight out; the inner ball's net takes
        one diagonal step into the gap beside the outer ball, on the side a quarter turn
        from the way out (the same side for every pair, so the escaped tracks come out
        N, P, N, P at half the pitch), then straight out beside it. Both stay on the balls'
        layer, without vias, to just past the courtyard. Returns {"paths": {net: points},
        "items": {net: items}, "mid", "u", "layer"} or None when the pair is not like that
        or the escape does not fit."""
        if padL.ref != padF.ref or not (padL.smd and padF.smd) or padL.layers != padF.layers:
            return None
        grid = self.gridArray(padL.ref)
        if grid is None:
            return None
        pitch, (x0, y0, x1, y1) = grid
        if abs(math.dist(padL.center, padF.center) - pitch) > 1e-3:
            return None
        for outer, inner in ((padL, padF), (padF, padL)):
            u = self.unit(inner.center, outer.center)
            u = (round(u[0]), round(u[1]))
            ox, oy = outer.center
            edge = {(0, -1): abs(oy - y0), (0, 1): abs(oy - y1), (1, 0): abs(ox - x1), (-1, 0): abs(ox - x0)}
            if edge.get(u, 1.0) < 1e-3:
                break
        else:
            return None
        crt = self.m.footprints[padL.ref].courtyard
        bx0, by0, bx1, by1 = crt.bounds if crt is not None else (x0 - pitch, y0 - pitch, x1 + pitch, y1 + pitch)
        reach = {(0, -1): oy - by0, (0, 1): by1 - oy, (1, 0): bx1 - ox, (-1, 0): ox - bx0}[u] + self.ESCAPE_PAST_MM
        layer, half, O, I = outer.layers[0], pitch / 2, outer.center, inner.center
        # the quarter turn, the same for every pair: the other side would swap this pair's
        # two nets over and take the gap its neighbour needs
        s = (-u[1], u[0])
        G = (I[0] + (u[0] + s[0]) * half, I[1] + (u[1] + s[1]) * half)
        paths = {outer.net: [O, (O[0] + u[0] * reach, O[1] + u[1] * reach)],
                 inner.net: [I, G, (O[0] + s[0] * half + u[0] * reach, O[1] + s[1] * half + u[1] * reach)]}
        items = {n: [self.escapeItem(n, layer, a, b, rule) for a, b in zip(p, p[1:])]
                 for n, p in paths.items()}
        hits = [o for its in items.values() for it in its for o in self.blocking(it)]
        if hits or not self.pairClear(items[outer.net], items[inner.net]):
            what = ", ".join(sorted({f"{self.netName.get(o.net, 'no net')} {o.kind}"
                                     + (f" {o.pad.ref}.{o.pad.num}" if o.kind == "pad" else "")
                                     for o in hits})) or "its own partner"
            self.log(f"WARNING: pair {outer.net}/{inner.net} cannot escape {padL.ref} on the side the "
                     f"other pairs use: {what} in the way")
            return None
        ends = [p[-1] for p in paths.values()]
        return dict(paths=paths, items=items, u=u, layer=layer,
                    mid=((ends[0][0] + ends[1][0]) / 2, (ends[0][1] + ends[1][1]) / 2))
    PAIR_RETRY_SEARCHES = 16   # searches the side retries may take: every combination once, and a few more

    def pairEndSlots(self, lead, res):
        """(start, end) slot specs that repeat how a centreline left its start and came into
        its end: (point just behind the end, outward direction)."""
        runs = self.pathToGeometry(lead, res)[0]
        pts = [p for _, ps, _ in runs for p in ps]
        out = []
        for seq in (pts, pts[::-1]):
            p0 = seq[0]
            p1 = next((q for q in seq[1:] if math.dist(q, p0) > 1e-6), None)
            if p1 is None:
                out.append(None)
                continue
            u = self.unit(p0, p1)
            out.append(((p0[0] - u[0] * self.k.grid, p0[1] - u[1] * self.k.grid), u))
        return tuple(out)

    def searchPair(self, lead, follow, layers, winPad, extraMargin, viaMm, reach=0.0, sides=(0, 0), avoid=(),
                   keep=(None, None)):
        """One search for both nets of a pair: a centreline wide enough for two tracks at
        the pair gap, from between the two start pads to between the two end pads.
        sides: (start, end), each 0 or +-1: keep that end of the centreline on one side of
        the line through its two pads, so it arrives from that side (the side that does
        not swap the two nets over). avoid: [(x, y, r)] where the centreline may not start
        or end (a spot an earlier try could not get the pads' legs to). keep: (start, end),
        each None or (point, outward direction): an unslotted end leaves from that point in
        that direction (where and how an earlier try left)."""
        sp, k = self.sp, self.k
        rule = self.ruleForConn(lead)
        gap = self.m.classes[rule.cls].pairGap
        half = (rule.width + gap) / 2
        hv = (rule.viaDia + max(rule.clearance, gap)) / 2
        W = 2 * rule.width + gap
        crule = NetRule(W, W, rule.clearance, 2 * hv + rule.viaDia, rule.viaDrill, rule.cls)
        srcItems = self.padItems(lead.a) + self.padItems(follow.a)
        dstItems = self.padItems(lead.b) + self.padItems(follow.b)
        if len(srcItems) < 2 or len(dstItems) < 2:
            return None
        pads = [lead.a, follow.a, lead.b, follow.b]
        xs = [p.center[0] for p in pads]
        ys = [p.center[1] for p in pads]
        win = sp.winFor((min(xs), min(ys), max(xs), max(ys)), winPad)
        # the centreline keeps clear of everything, the four pads included: each track
        # leaves its pad on its own legs, so the pair never runs along a partner's pad
        cost, viaok, wideOk, _ = self.buildCost(lead, crule, win, layers, [], [], self.movable, extraMargin,
                                                      ownNets=(-1,), ownPads=srcItems + dstItems)
        i0, j0, i1, j1 = win
        cy, cx = sp.cellCenters(win)

        walls = np.zeros((i1 - i0, j1 - j0), bool)
        noVia = np.zeros((i1 - i0, j1 - j0), bool)
        slots = []   # (mid, outward unit, length) of each slotted end, start first

        def ends(a, b, items, side, spec=None):
            # close to the two pads, but far enough from both that each track's start is
            # clear of the other net's pad: pins too tight for two tracks between them
            # (an ESD array, a connector) get short legs out to where the pair starts
            m = np.zeros((len(layers), i1 - i0, j1 - j0), bool)
            mid = ((a.center[0] + b.center[0]) / 2, (a.center[1] + b.center[1]) / 2)
            r = max(half + k.grid, reach)
            disk = (cx - mid[0]) ** 2 + (cy - mid[1]) ** 2 <= r ** 2
            if side or spec:
                # a slot straight out from the pad pair on that side (or from a given point
                # in a given direction), walled along its length, so the centreline can
                # only come in head-on from there
                if spec:
                    mid, un = spec
                else:
                    L = math.dist(a.center, b.center) or 1e-9
                    ud = ((a.center[0] - b.center[0]) / L, (a.center[1] - b.center[1]) / L)
                    un = (-ud[1] * side, ud[0] * side)
                ud = (un[1], -un[0])
                along = (cx - mid[0]) * ud[0] + (cy - mid[1]) * ud[1]
                out = (cx - mid[0]) * un[0] + (cy - mid[1]) * un[1]
                lane = np.abs(along) <= 1.5 * k.grid
                disk = lane & (out > 0) & (out <= r + 1.5)
            else:
                out = None
            stages = [int(disk.sum())]
            pads = np.zeros((i1 - i0, j1 - j0), bool)
            for it in items:
                self.paint(pads, win, it)
            if pads.any():
                disk &= edt(pads) * k.grid >= half + rule.width / 2 + rule.clearance
            stages.append(int(disk.sum()))
            # and room for both tracks' starts beside the centreline, exactly
            need = half + rule.width / 2 + rule.clearance + 2 * k.grid
            for li, l in enumerate(layers):
                if all(l in it.layers for it in items):
                    m[li] = disk & (self.clearDist(0, l, win, rule.clearance, fixedOnly=self.movable, nets=(-1,)) >= need)
            stages.append(int(m.sum()))
            m &= cost >= 0
            stages.append(int(m.sum()))
            if os.environ.get("HR_TRACE_PAIR") and not m.any():
                self.log(f"pair {lead.net}/{follow.net}: no cells at {a.ref}.{a.num}/{b.ref}.{b.num}: "
                         f"near {stages[0]}, clear of the pads {stages[1]}, room beside {stages[2]}, "
                         f"routable {stages[3]}")
            if out is not None and m.any():
                # only the slot's inner end: the centreline then has to run out along it,
                # far enough (SLOT_MM) to set its direction, between walls, and closed behind
                # the pads (on a layer the pads are not on, the way in would be from behind)
                first = out[m.any(axis=0)].min()
                m &= (out <= first + 2 * k.grid)[None]
                length = first + self.SLOT_MM
                slots.append((mid, un, length))
                beside = np.abs(along) <= half + 0.5
                walls[(~lane) & beside & (out > -0.1) & (out <= length - k.grid)] = True
                walls[beside & (out <= 0) & (out > -(half + 1.0))] = True
                # and no layer change along it: the two vias need the slot behind them to
                # splay apart, or one net's track runs through the other's via
                noVia[(np.abs(along) <= hv + rule.viaDia) & (out <= length + 2 * hv)] = True
            return m
        # an end a BGA escape fixes leaves straight ahead from where the escape stops
        fs, fd = self.forcedEnds
        src = ends(lead.a, follow.a, srcItems, 0 if fs else sides[0], fs or (keep[0] if not sides[0] else None))
        dst = ends(lead.b, follow.b, dstItems, 0 if fd else sides[1], fd or (keep[1] if not sides[1] else None))
        if walls.any():
            cost[:, walls] = -1
            src &= cost >= 0
            dst &= cost >= 0
        viaok[noVia] = 0
        for x, y, rr in avoid:
            spot = (cx - x) ** 2 + (cy - y) ** 2 <= rr * rr
            src &= ~spot[None]
            dst &= ~spot[None]

        trace = os.environ.get("HR_TRACE_PAIR")
        if not src.any() or not dst.any():
            if trace:
                self.log(f"pair {lead.net}/{follow.net}: reach {reach} winPad {winPad}: "
                         f"{int(src.sum())} start cells, {int(dst.sum())} end cells")
            return None
        cells, _ = self.runKernel(lead, cost, viaok, wideOk, np.flatnonzero(src).astype(np.int32),
                                  dst.astype(np.uint8), None, win, layers, viaMm, False)
        if cells is None:
            if trace:
                self.log(f"pair {lead.net}/{follow.net}: reach {reach} winPad {winPad}: no path "
                         f"({int(src.sum())} start cells, {int(dst.sum())} end cells)")
            return None
        return dict(cells=cells, terminalVia=False, srcItems=srcItems, dstItems=dstItems, rule=crule,
                    slots=slots,
                    win=win, half=half, hv=hv, trackRule=rule)

    def layPair(self, lead, follow, res):
        """Two sets of items from a pair's centreline: each net on its own side, vias
        splayed apart at every layer change, each pad joined to its track's start with
        straight legs. Returns (itemsA, itemsB) or None (the pair would have to cross)."""
        rule, crule = res["trackRule"], res["rule"]
        half, hv = res["half"], res["hv"]
        w = rule.width
        runs, _ = self.pathToGeometry(lead, res)
        # the centreline is pulled tight as nobody's copper of double width: it must keep
        # clear of the pads of both nets, as the search did
        g = self.k.grid

        def inSlot(p):
            """The slot p lies in (its lane), if any."""
            for mid, un, length in res.get("slots", ()):
                rel = (p[0] - mid[0], p[1] - mid[1])
                out = rel[0] * un[0] + rel[1] * un[1]
                along = rel[0] * -un[1] + rel[1] * un[0]
                if abs(along) <= 2 * g and -g <= out <= length + g:
                    return mid, un, length
            return None

        def tighten(layer, pts):
            """pullTight, except along a slot: the centreline leaves (or enters) the pads
            head-on there, which is the point of the slot, and a shortcut would cut it."""
            head = tail = 0
            if len(pts) > 2 and inSlot(pts[0]):
                while head + 1 < len(pts) - 1 and inSlot(pts[head + 1]):
                    head += 1
            if len(pts) > 2 and inSlot(pts[-1]):
                while tail + 1 < len(pts) - 1 - head and inSlot(pts[-2 - tail]):
                    tail += 1
            mid = pts[head:len(pts) - tail]
            if len(mid) > 2:
                mid = self.pullTight(lead, layer, mid, [True] * len(mid), crule)[0]
            out = ([pts[0]] if head else []) + list(mid) + ([pts[-1]] if tail else [])
            return [p for i, p in enumerate(out) if i == 0 or p != out[i - 1]]
        self.asForeign = True
        try:
            tight = [(layer, tighten(layer, pts)) for layer, pts, wide in runs]
        finally:
            self.asForeign = False

        def runDir(ri, atStart):
            """Direction of the centreline at a run's start or end; a lone-point run takes
            the nearest run's before it (at its end), else after it (at its start). Two
            lone-point runs side by side had sent this back and forth for ever."""
            pts = tight[ri][1]
            if len(pts) >= 2:
                return self.unit(pts[0], pts[1]) if atStart else self.unit(pts[-2], pts[-1])
            for rj in range(ri - 1, -1, -1):
                if len(tight[rj][1]) >= 2:
                    return self.unit(tight[rj][1][-2], tight[rj][1][-1])
            for rj in range(ri + 1, len(tight)):
                if len(tight[rj][1]) >= 2:
                    return self.unit(tight[rj][1][0], tight[rj][1][1])
            return (1.0, 0.0)

        def leftOf(padA, padB, u):
            """+1 when padA lies to the left of padB looking along u, -1 to the right, 0
            when they are in line (then the other end decides)."""
            dx, dy = padA.center[0] - padB.center[0], padA.center[1] - padB.center[1]
            v = -u[1] * dx + u[0] * dy
            return 0 if abs(v) < 0.05 else (1 if v > 0 else -1)
        p0, u0 = tight[0][1][0], runDir(0, True)
        p1, u1 = tight[-1][1][-1], runDir(len(tight) - 1, False)
        sA0, sA1 = leftOf(lead.a, follow.a, u0), leftOf(lead.b, follow.b, u1)
        sA0, sA1 = sA0 or sA1 or 1, sA1 or sA0 or 1
        sB0 = -sA0
        trace = os.environ.get("HR_TRACE_PAIR")
        if trace:
            self.log(f"pair {lead.net}/{follow.net}: centreline {[(l, [(round(x, 3), round(y, 3)) for x, y in pts]) for l, pts in tight]} sides {sA0}/{sB0}")
        self.pairCrossed = sA0 != sA1
        if sA0 != sA1:   # the pads ask for opposite sides: the pair would have to cross
            if trace:
                self.log(f"pair {lead.net}/{follow.net}: would cross; start {p0} dir {u0}, end {p1} dir {u1}")
            return None
        # at a layer change the two vias sit either side of the centreline on the
        # bisector of the incoming and outgoing directions, so each net stays on its side
        # through a turn; the tracks splay out to them and back
        viaPos = {}
        for ri in range(len(tight) - 1):
            V = tight[ri][1][-1]
            uin, uout = runDir(ri, False), runDir(ri + 1, True)
            nb = (-(uin[1] + uout[1]), uin[0] + uout[0])
            L = math.hypot(*nb)
            nb = (nb[0] / L, nb[1] / L) if L > 1e-6 else (-uin[1], uin[0])
            # at a turn only part of the splay is sideways to the tracks running in and
            # out: splay further, so each via stays clear of the other net's track
            side = min(abs(uin[0] * nb[1] - uin[1] * nb[0]), abs(uout[0] * nb[1] - uout[1] * nb[0]))
            reachV = max(hv, (rule.viaDia / 2 + w / 2 + rule.clearance - half + self.k.grid / 2) / max(side, 0.3))
            for sign in (1, -1):
                viaPos[(ri, sign)] = (V[0] + nb[0] * sign * reachV, V[1] + nb[1] * sign * reachV)
        plan = []   # per net: (conn, [(layer, points)], via points)
        for conn, sign in ((lead, sA0), (follow, sB0)):
            d = sign * half
            polys = []
            for ri, (layer, pts) in enumerate(tight):
                off = self.offsetPolyline(pts, d)
                s = hv - half
                if ri < len(tight) - 1:              # ends in a via
                    V, u = pts[-1], runDir(ri, False)
                    n = (-u[1], u[0])
                    vp = viaPos[(ri, sign)]
                    if len(pts) >= 2 and math.dist(pts[-2], pts[-1]) > s + 0.05:
                        off[-1] = (V[0] - u[0] * s + n[0] * d, V[1] - u[1] * s + n[1] * d)
                        off.append(vp)
                    else:
                        off[-1] = vp
                if ri > 0:                            # starts at a via
                    V, u = pts[0], runDir(ri, True)
                    n = (-u[1], u[0])
                    vp = viaPos[(ri - 1, sign)]
                    if len(pts) >= 2 and math.dist(pts[0], pts[1]) > s + 0.05:
                        off[0] = (V[0] + u[0] * s + n[0] * d, V[1] + u[1] * s + n[1] * d)
                        off.insert(0, vp)
                    else:
                        off[0] = vp
                polys.append((layer, off))
            plan.append((conn, polys, [vp for (ri, sg), vp in viaPos.items() if sg == sign]))

        def merged(pts):
            """Without repeated points and without the middle point of collinear pieces."""
            out = []
            for p in pts:
                if out and math.dist(out[-1], p) < 1e-6:
                    continue
                if len(out) >= 2 and self.heading(out[-2], out[-1]) == self.heading(out[-1], p):
                    out[-1] = p
                else:
                    out.append(p)
            return self.foldJogs(out)

        def pieces(conn, polys, vias):
            items = [self.trackItem(conn.net, layer, p, q, w, rule.clearance, 0)
                     for layer, pts in polys for p, q in zip(merged(pts), merged(pts)[1:])]
            return items + [self.viaItem(conn.net, vp, rule, 0) for vp in vias]
        # the legs from each pad to its track, with the pair's own copper in view so a leg
        # that has to go round a neighbouring pin does not land on the partner's track;
        # then each end is pulled tight (legs plus the track's first bend) so the join
        # reads as one line
        temp = []
        try:
            for conn, polys, vias in plan:
                for it in pieces(conn, polys, vias):
                    self.sp.add(it)
                    temp.append(it)
            for conn, polys, vias in plan:
                for end, pad in ((0, conn.a), (-1, conn.b)):
                    layer, pts = polys[end]
                    p = pts[0] if end == 0 else pts[-1]
                    legs = self.padLegs(conn, layer, pad, p, rule)
                    if legs is None:
                        legs = self.legRoute(conn, pad, p, layer, rule)
                    if legs is None:
                        ep = tight[0][1][0] if end == 0 else tight[-1][1][-1]
                        self.pairLegFail = ep
                        if trace:
                            probe = self.trackItem(conn.net, layer, pad.center, p, rule.width, rule.clearance, 0)
                            self.log(f"pair {lead.net}/{follow.net}: no way from {pad.ref}.{pad.num} {pad.center} to {p}; "
                                     f"a straight leg hits {[(o.kind, o.tag, self.netName.get(o.net, o.net), o.layers) for o in self.check(probe)][:6]}")
                        return None
                    # a tiny first piece of the track (the search's first step) may go too
                    if end == 0:
                        k = 2 if len(pts) > 2 and math.dist(pts[0], pts[1]) < 0.3 else 1
                        head = legs + pts[:k]
                        head, _ = self.pullTight(conn, layer, head, [False] * len(head), rule)
                        polys[end] = (layer, head + pts[k:])
                    else:
                        k = 2 if len(pts) > 2 and math.dist(pts[-2], pts[-1]) < 0.3 else 1
                        tail = pts[-k:] + legs[::-1]
                        tail, _ = self.pullTight(conn, layer, tail, [False] * len(tail), rule)
                        polys[end] = (layer, pts[:-k] + tail)
        finally:
            for it in temp:
                self.sp.remove(it.iid)
                it.stamped = []
        return [pieces(conn, polys, vias) for conn, polys, vias in plan]

    def legRoute(self, conn, pad, target, layer, rule):
        """A short search from a pad to a point on one layer (a pair's track start that no
        straight leg reaches): the points from the pad to just before the target, or None."""
        sp = self.sp
        srcItems = self.padItems(pad)
        if layer not in pad.layers or not srcItems:
            return None
        c = pad.center
        bounds = (min(c[0], target[0]), min(c[1], target[1]), max(c[0], target[0]), max(c[1], target[1]))
        for winPad in (1.5, 3.0):
            win = sp.winFor(bounds, winPad)
            cost, viaok, wideOk, _ = self.buildCost(conn, rule, win, [layer], srcItems, [], False, 0.0)
            src = self.endpointCells(srcItems, [layer], win, cost)
            cy, cx = sp.cellCenters(win)
            near = (cx - target[0]) ** 2 + (cy - target[1]) ** 2
            dst = (near <= (1.5 * sp.g) ** 2)[None] & (cost >= 0)
            if not src.any() or not dst.any():
                continue
            cells, _ = self.runKernel(conn, cost, viaok, wideOk, np.flatnonzero(src).astype(np.int32),
                                      dst.astype(np.uint8), None, win, [layer], None, False)
            trace = os.environ.get("HR_TRACE_PAIR")
            if cells is None:
                if trace:
                    self.log(f"leg {conn.net} {pad.ref}.{pad.num} -> {target}: no path in window {winPad}")
                continue
            res = dict(cells=cells, terminalVia=False, srcItems=srcItems, dstItems=[], rule=rule)
            (lyr, pts, wide), = self.pathToGeometry(conn, res)[0]
            entry, owner = self.entryLegs(conn, layer, pts[0], srcItems, rule)
            pts = entry[::-1] + pts
            wide = [False] * len(entry) + wide
            for corner in self.legs(pts[-1], target):
                tail = [pts[-1], target] if corner is None else [pts[-1], corner, target]
                if self.pathOk(conn, layer, tail, rule.width, rule):
                    pts = pts + tail[1:]
                    wide = wide + [False] * (len(tail) - 1)
                    break
            else:
                if trace:
                    self.log(f"leg {conn.net} {pad.ref}.{pad.num} -> {target}: path ends at {pts[-1]}, no clear tail")
                continue
            pts, widths = self.pullTight(conn, layer, pts, wide, rule)
            return pts[:-1]
        return None

    def padLegs(self, conn, layer, pad, p, rule):
        """Points from the pad's centre to p (not including p): straight or one bend, the
        first leg along the pad's long axis when it can be."""
        c = pad.center
        if math.dist(c, p) < 1e-6:
            return [c]
        minx, miny, maxx, maxy = pad.poly.bounds
        axis = (1, 0) if maxx - minx >= maxy - miny else (0, 1)
        best = None
        for corner in self.legs(c, p):
            path = [c, p] if corner is None else [c, corner, p]
            if not self.pathOk(conn, layer, path, rule.width, rule):
                continue
            h = self.heading(path[0], path[1])
            along = (abs(h[0]), abs(h[1])) == axis
            if along or best is None:
                best = path[:-1]
            if along:
                break
        return best

    def pairClear(self, itemsA, itemsB):
        """The two nets' new items against each other (the board check cannot see them)."""
        for a in itemsA:
            for b in itemsB:
                if not set(a.layers) & set(b.layers):
                    continue
                if a.geom.distance(b.geom) < max(a.clearance, b.clearance) - 1e-6:
                    return False
                if a.kind == "via" and b.kind == "via" and \
                        math.dist(a.pts[0], b.pts[0]) - a.drill / 2 - b.drill / 2 < self.m.minHoleToHole:
                    return False
        return True

    def commitPair(self, conn, items):
        rid = self.nextRid
        self.nextRid += 1
        for it in items:
            it.route = rid
            self.sp.add(it)
            self.netItems.setdefault(it.net, set()).add(it.iid)
        r = Route(rid, conn, [it.iid for it in items], [("pad", conn.a.pid), ("pad", conn.b.pid)],
                  set(), paired=True)
        self.routes[rid] = r
        conn.routed = True
        conn.rid = rid
        return r

    def layablePair(self, lead, follow, res):
        """The two nets' items for a pair centreline, or None when they would cross, miss
        a pad or fail the exact checks."""
        self.pairCrossed = False
        self.pairLegFail = None
        laid = self.layPair(lead, follow, res)
        if laid is None:
            return None
        itemsA, itemsB = laid
        bad = [it for it in itemsA + itemsB if self.check(it)]
        if self.movable and bad:
            # a movable search may run through the designer's copper: those pieces are its
            # price (nudged aside by the caller); anything else still fails the pair
            hit = [o for it in bad for o in self.check(it)]
            if all(o.kind in ("track", "via") and o.route < 0 and self.nudgeable(o.route) for o in hit):
                bad = []
        if bad or self.viaSpacing(itemsA) or self.viaSpacing(itemsB) or not self.pairClear(itemsA, itemsB):
            if os.environ.get("HR_TRACE_PAIR"):
                close = [(round(a.geom.distance(b.geom), 3), a.pts, b.pts) for a in itemsA for b in itemsB
                         if set(a.layers) & set(b.layers) and a.geom.distance(b.geom) < max(a.clearance, b.clearance) - 1e-6]
                self.log(f"pair {lead.net}/{follow.net}: {len(bad)} pieces fail the exact check, "
                         f"cross clear {self.pairClear(itemsA, itemsB)} {sorted(close)[:2]}: "
                         + "; ".join(f"{it.kind} {it.layers[0]} {it.pts} w{it.width} hits "
                                     f"{[(o.kind, o.tag, self.netName.get(o.net, o.net), o.layers, o.pts) for o in self.check(it)]}"
                                     for it in bad[:3]))
            return None
        return itemsA, itemsB

    def routePair(self, lead, follow, layers, winPads, viaMm=None):
        """Lay both nets of a pair together; True when both are now routed. Tried once per
        pair (repairPair asks again at the end). An end on two neighbouring balls of a BGA
        escapes the ball grid first (pairEscape), one on two neighbouring pins of a row runs
        straight out of them (rowEscape)."""
        if lead.routed or follow.routed or self.connected(lead) or self.connected(follow) \
                or lead.pairTried:
            return False
        lead.pairTried = follow.pairTried = True
        laid = self.layPairEscaped(lead, follow, layers, winPads, viaMm)
        if laid is None:
            return False
        self.commitPair(lead, laid[0])
        self.commitPair(follow, laid[1])
        return True

    def layPairEscaped(self, lead, follow, layers, winPads, viaMm):
        """Both nets' items for a pair, out of its pins first where they need it (a BGA's
        balls, a row of pins), or None; nothing is committed."""
        holder = lead if lead.escapes is not None else follow if follow.escapes is not None else None
        reserved = holder is not None
        if holder is not None:
            self.dropFronts(id(holder))
        found = holder.escapes if reserved else self.findEscapes(lead, follow)
        if holder is not None:
            holder.escapes = None
        esc = {end: e for end, pad in ((0, lead.a), (1, lead.b)) for e in found
               if pad is not None and e["paths"][lead.net][0] == pad.center}
        if not esc:
            laid = self.findPair(lead, follow, layers, winPads, viaMm)
        else:
            # out of the pins first: the escapes' tracks are down (reserved before any pair
            # was routed, or now), and the pair is found from where they end, as if the
            # pins were there, leaving straight ahead
            added, views = [it for e in esc.values() for its in e["items"].values() for it in its], []
            if not reserved:
                for it in added:
                    self.sp.add(it)
                    self.netItems.setdefault(it.net, set()).add(it.iid)
            for conn in (lead, follow):
                v = copy.copy(conn)
                for end, e in esc.items():
                    pad = conn.a if end == 0 else conn.b
                    setattr(v, "a" if end == 0 else "b",
                            EscapeEnd(pad, e["paths"][conn.net][-1], e["layer"], e["items"][conn.net]))
                views.append(v)
            self.forcedEnds = tuple((esc[end]["mid"], esc[end]["u"]) if end in esc else None for end in (0, 1))
            try:
                laid = self.findPair(views[0], views[1], layers, winPads, viaMm)
            finally:
                self.forcedEnds = (None, None)
                for it in added:
                    self.sp.remove(it.iid)
                    self.netItems[it.net].discard(it.iid)
                    it.stamped = []
            if laid is not None:
                laid = tuple([it for e in esc.values() for it in e["items"][conn.net]] + items
                             for conn, items in zip((lead, follow), laid))
            if os.environ.get("HR_TRACE_PAIR"):
                at = ", ".join(sorted({(lead.a if end == 0 else lead.b).ref for end in esc}))
                self.log(f"pair {lead.net}/{follow.net}: escaped the pins of {at}"
                         f"{'' if laid else '; no pair from there'}")
        return laid

    def routePairNudged(self, lead, follow, layers, winPads, viaMm=None):
        """routePair's search once more, the designer's copper passable at a price; the
        pieces the pair then runs into are nudged aside (Router.nudge). Tried once."""
        if not self.k.nudge or lead.pairNudgeTried or lead.routed or follow.routed:
            return False
        lead.pairNudgeTried = follow.pairNudgeTried = True
        self.movable = True
        try:
            laid = self.layPairEscaped(lead, follow, layers, winPads, viaMm)
        finally:
            self.movable = False
        # the pieces this pair runs into, from its own items (the search tried several)
        hits = {o.route for it in (laid[0] + laid[1] if laid else []) for o in self.check(it)}
        if laid is None or not hits or len(hits) > self.k.nudgeMaxPieces or not all(self.nudgeable(r) for r in hits):
            if os.environ.get("HR_TRACE_PAIR"):
                self.log(f"pair {lead.net}/{follow.net}: movable search " + ("found no pair" if laid is None else
                         f"would nudge {len(hits)} piece(s), {sum(self.nudgeable(r) for r in hits)} nudgeable"))
            return False

        def place():
            if any(self.check(it) for it in laid[0] + laid[1]):
                return None
            self.commitPair(lead, laid[0])
            self.commitPair(follow, laid[1])
            return [lead.rid, follow.rid]
        return self.nudge(hits, place, self.log)

    def findPair(self, lead, follow, layers, winPads, viaMm):
        """Both nets' items for a pair laid together, or None. When the cheapest
        centreline cannot be laid (the two nets would cross, or one's legs would run into
        the other's pad), the search runs again with each end kept on one side of its pad
        pair, and the shortest of those that lays cleanly is used."""
        trace = os.environ.get("HR_TRACE_PAIR")
        retried = False     # the side retries run once: a wider window does not move the pads
        for reach in (0.0, self.k.pairStartMm, 2 * self.k.pairStartMm):   # between the pads first, then near them
            for wp in winPads:
                retry = False
                for extra in (0.0, 0.03):
                    res = self.searchPair(lead, follow, layers, wp, extra, viaMm, reach)
                    if res is None:
                        break           # no path in this window: a wider margin will not help
                    laid = self.layablePair(lead, follow, res)
                    if laid is None:
                        # it would cross, or it came in along the line of a pad pair and a
                        # leg runs into the partner's pad: another side may keep it apart
                        retry = True
                        if self.pairCrossed:
                            break
                        continue        # or a raster error: once more with margin
                    if trace:
                        self.log(f"pair {lead.net}/{follow.net}: laid together")
                    return laid
                if retry and not retried:
                    retried = True
                    best = None
                    # first keep the unslotted end where the first try had it (its legs may
                    # well fit there), then let it roam
                    first = res if res is not None else None
                    ends_ = self.pairEndSlots(lead, first) if first is not None else (None, None)
                    tries = [(sd, ends_) for sd in ((0, 1), (0, -1), (1, 0), (-1, 0))] if first is not None else []
                    tries += [(sd, (None, None)) for sd in ((0, 0), (0, 1), (0, -1), (1, 0), (-1, 0),
                                                            (1, 1), (1, -1), (-1, 1), (-1, -1))]
                    budget = self.PAIR_RETRY_SEARCHES
                    for sides, keep in tries:
                        if budget <= 0:
                            break
                        avoid = []
                        for _ in range(8):
                            if budget <= 0:
                                break
                            budget -= 1
                            res = self.searchPair(lead, follow, layers, wp, 0.0, viaMm, reach, sides, avoid, keep)
                            laid = self.layablePair(lead, follow, res) if res is not None else None
                            if trace:
                                self.log(f"pair {lead.net}/{follow.net}: sides {sides}{' kept' if keep[0] else ''} reach {reach} winPad {wp}: "
                                         + ("no path" if res is None else "laid" if laid else
                                            "would cross" if self.pairCrossed else "does not lay"))
                            if laid is not None or res is None or self.pairLegFail is None:
                                break
                            # the pads' legs could not reach that end: start (or end) elsewhere
                            avoid.append((self.pairLegFail[0], self.pairLegFail[1], 0.15))
                        if laid is None:
                            continue
                        length = sum(math.dist(*it.pts) for it in laid[0] + laid[1] if it.kind == "track")
                        if best is None or length < best[0]:
                            best = (length, laid, sides)
                    if best is not None:
                        if trace:
                            self.log(f"pair {lead.net}/{follow.net}: laid together from the side that keeps "
                                     f"the polarity {best[2]} ({best[0]:.1f} mm of track)")
                        return best[1]
        return None

    # ---- differential pairs -------------------------------------------------------------
    def coupling(self, c1, c2, reach=0.35):
        """Share of c1's track length that runs beside c2's tracks (same layer, edge gap
        within reach)."""
        if c1.rid not in self.routes or c2.rid not in self.routes:
            return 0.0
        t1 = [self.sp.items[i] for i in self.routes[c1.rid].items if self.sp.items[i].kind == "track"]
        t2 = [self.sp.items[i] for i in self.routes[c2.rid].items if self.sp.items[i].kind == "track"]
        total = near = 0.0
        for a in t1:
            seg = LineString(a.pts)
            n = max(2, int(seg.length / 0.2) + 1)
            for i in range(n):
                p = seg.interpolate(i / (n - 1), normalized=True)
                total += seg.length / n
                if any(b.layers == a.layers and LineString(b.pts).distance(p) <= (a.width + b.width) / 2 + reach
                       for b in t2):
                    near += seg.length / n
        return near / total if total else 0.0

    def viaCount(self, c):
        r = self.routes.get(c.rid)
        return sum(1 for i in r.items if self.sp.items[i].kind == "via") if r else 0

    def pairState(self, lead, follow):
        """(difference in the two wires' via counts, coupling): a pair whose wires change
        layer a different number of times is not matched, however long its tracks are."""
        return abs(self.viaCount(lead) - self.viaCount(follow)), self.coupling(lead, follow)

    def repairPair(self, lead, follow, layers, winPads, viaMm):
        """Rip both nets of a pair that is loosely coupled or whose wires have different
        via counts, and route them again together; keep the new pair only if its via counts
        are closer (coupling no worse by more than 0.1), or as close and it couples better."""
        old = [self.routes.get(c.rid) for c in (lead, follow)]
        if any(r is None or self.children.get(r.rid) for r in old):
            return False
        vBefore, before = self.pairState(lead, follow)
        for r in old:
            r.oldItems = [self.sp.items[i] for i in r.items]
            self.rip(r.rid)
        lead.pairTried = follow.pairTried = False
        mark = self.nextRid
        for c in (lead, follow):
            # routing the lead lays the pair together: the follow is then routed already
            if not self.connected(c) and self.route(c, layers, winPads, viaMm=viaMm)[0] != "ok":
                break
        if all(self.connected(c) and c.rid in self.routes for c in (lead, follow)):
            vAfter, after = self.pairState(lead, follow)
            if (vAfter < vBefore and after >= before - 0.1) or (vAfter <= vBefore and after > before + 0.1):
                return True
        # not better: everything this try laid comes up (both wires, when they were laid
        # together), and the pair goes back as it was
        for rid in sorted((r for r in self.routes if r >= mark), reverse=True):
            self.rip(rid)
        for r in old:
            self.restore(r)
        return False

    # ---- length matching ----------------------------------------------------------------
    def netLength(self, net):
        """A net's track length, plus each via's barrel between the layers it joins when
        the board counts via height (as KiCad's skew check then does)."""
        nid = self.netId[net]
        items = [self.sp.items[i] for i in self.netItems.get(nid, ())]
        total = sum(math.dist(*it.pts) for it in items if it.kind == "track")
        if self.m.viaHeight and self.m.layerZ:
            total += sum(self.viaBarrel(nid, it) for it in items if it.kind == "via")
        return total

    def viaBarrel(self, nid, via):
        """Height of a via between the outermost layers on which its net's copper meets
        it (tracks ending on it, pads around it)."""
        p = via.pts[0]
        touch = set()
        for it in self.sp.query(self.allLayers, (p[0] - 1e-3, p[1] - 1e-3, p[0] + 1e-3, p[1] + 1e-3)):
            if it.net != nid or it is via:
                continue
            if it.kind == "track" and any(math.dist(q, p) < 1e-3 for q in it.pts):
                touch.update(it.layers)
            elif it.kind == "pad" and it.geom.buffer(1e-3).contains(Point(p)):
                touch.update(it.layers)
        zs = [self.m.layerZ[l] for l in touch if l in self.m.layerZ]
        return max(zs) - min(zs) if len(zs) >= 2 else 0.0

    @staticmethod
    def serpentine(p, q, w, side, extra, amax, pitch, amin=None, atEnd=False):
        """The run p->q with trapezoid bumps (45 deg flanks, flat top) to one side that add
        up to `extra` mm of length, at most `amax` high: few and tall, as a person draws
        them. Returns (points, mm added), or None when the run is too short."""
        L = math.dist(p, q)
        if L < 1e-6:
            return None
        u = ((q[0] - p[0]) / L, (q[1] - p[1]) / L)
        n = (-u[1] * side, u[0] * side)
        top = max(2 * w, pitch)                 # a bump's flat top
        gap = max(0.5 * amax, pitch)            # between bumps
        margin = max(2 * w, 0.3)
        perA = 2 * (math.sqrt(2) - 1)           # mm gained per mm of amplitude
        amin = max(2 * w, 0.3) if amin is None else amin
        if extra < perA * amin or amax < amin - 1e-9:
            return None
        nb = math.ceil(extra / (perA * amax))
        A = min(amax, extra / (nb * perA))
        while nb >= 1 and nb * (2 * A + top) + (nb - 1) * gap > L - 2 * margin:
            nb -= 1
            A = min(amax, extra / (nb * perA)) if nb else 0.0
        if nb < 1:
            return None
        span = nb * (2 * A + top) + (nb - 1) * gap
        x = L - margin - span if atEnd else (L - span) / 2   # atEnd: away from p (a pin)
        at = lambda a, b: (p[0] + u[0] * a + n[0] * b, p[1] + u[1] * a + n[1] * b)
        pts = [p]
        for _ in range(nb):
            pts += [at(x, 0), at(x + A, A), at(x + A + top, A), at(x + 2 * A + top, 0)]
            x += 2 * A + top + gap
        pts.append(q)
        return pts, nb * perA * A

    def lengthen(self, conn, extra, amax):
        """Add about `extra` mm to a routed connection with serpentines on its longest
        straight runs, each one verified exactly before it replaces the run. Returns the
        length added."""
        r = self.routes.get(conn.rid)
        if r is None:
            return 0.0
        added = 0.0
        trace = os.environ.get("HR_TRACE_PAIR")
        for _ in range(3):   # a bumped run leaves straight pieces either side: look again
            before = added
            added = self.lengthenPass(conn, r, extra, added, amax, trace)
            if added - before < 0.01 or extra - added < 0.05:
                break
        return added

    def lengthenPass(self, conn, r, extra, added, amax, trace):
        """One pass of lengthen over the route's runs as they are now."""
        # the pins' ways out first: a person keeps the run of a bus straight and makes up
        # length where the pair leaves its pins
        tracks = sorted((self.sp.items[i] for i in r.items if self.sp.items[i].kind == "track"),
                        key=lambda it: (it.tag != "escape", -math.dist(*it.pts)))
        mate = conn.pairMate
        mateRoute = self.routes.get(mate.rid) if mate is not None else None
        partner = [self.sp.items[i] for i in mateRoute.items if self.sp.items[i].kind == "track"] if mateRoute else []
        for it in tracks:
            if partner and self.alongside(it, partner):
                continue   # a bump here would break the pair's coupling (and step the bus)
            want = extra - added
            if want < 0.05:
                break
            if self.joinedByOthers(it, r):
                continue   # another route joins this piece: bending it would leave that one hanging
            if any(c.intersects(it.geom) for c in self.gridCourtyards()):
                continue   # under a BGA there is room for one track between balls, not for bumps
            if trace:
                self.log(f"lengthen {conn.net}: {math.dist(*it.pts):.2f} mm run {it.pts}")
            pitch = max(3 * it.width, it.width + it.clearance)
            # small bumps last: a fine pair in a tight bus has room for little else
            small = max(2 * it.width, it.width + 2 * it.clearance)
            p0, q0 = it.pts
            if it.tag == "escape":
                # a pin's way out: bumps only past the pins' ends, where the pins beside it
                # are no longer in the way
                pad = self.padUnder(conn.net, it.layers[0], p0)
                if pad is not None:
                    minx, miny, maxx, maxy = pad.poly.bounds
                    u = self.unit(p0, q0)
                    skip = abs(u[0]) * (maxx - minx) / 2 + abs(u[1]) * (maxy - miny) / 2 + 2 * it.clearance
                    if skip >= math.dist(p0, q0):
                        continue
                    p0 = (p0[0] + u[0] * skip, p0[1] + u[1] * skip)
            done = False
            amps = {amax, amax * 0.6, 0.7, amax * 0.35, 0.35, small}
            if it.tag == "escape":
                # out of a row of pins: not past the next pair's way out
                amps = {a for a in amps if a <= 0.9} or {small}
            for amp in sorted(amps, reverse=True):
                for side in (1, -1):
                    res = self.serpentine(p0, q0, it.width, side, want, amp, pitch, amin=min(small, 0.3),
                                          atEnd=it.tag == "escape")
                    if res is None:
                        if trace:
                            self.log(f"   amp {amp:.2f}: no bumps fit (want {want:.2f} mm)")
                        continue
                    pts, gain = res
                    if p0 != it.pts[0]:
                        pts = [it.pts[0]] + pts
                    layer = it.layers[0]
                    new = [self.trackItem(conn.net, layer, a, b, it.width, it.clearance, r.rid)
                           for a, b in zip(pts, pts[1:]) if a != b]
                    bad = [o for t in new for o in self.check(t, ignore={it.iid})]
                    # only what the bumps add: the run itself was allowed where it is
                    under = [t.pts for t in new if not t.geom.within(it.geom.buffer(1e-6)) and self.underBody(t, layer)]
                    if bad or under:
                        if trace:
                            self.log(f"   amp {amp:.2f} side {side}: hits {[(o.kind, self.netName.get(o.net, o.net)) for o in bad][:3]}"
                                     f"{'; under a body at ' + str(under[:2]) if under else ''}")
                        continue
                    self.sp.remove(it.iid)
                    self.netItems[it.net].discard(it.iid)
                    r.items.remove(it.iid)
                    for t in new:
                        self.sp.add(t)
                        self.netItems[t.net].add(t.iid)
                        r.items.append(t.iid)
                    added += gain
                    done = True
                    break
                if done:
                    break
        return added

    def alongside(self, it, partner):
        """Whether track `it` runs beside its pair partner for most of its length (within
        the pair's spacing on the same layer)."""
        rule = self.rules[self.netName[it.net]]
        reach = it.width + self.m.classes[rule.cls].pairGap + 0.05
        seg = LineString(it.pts)
        n = max(2, int(seg.length / 0.1) + 1)
        near = sum(1 for i in range(n)
                   if any(t.layers == it.layers and LineString(t.pts).distance(seg.interpolate(i / (n - 1), normalized=True)) <= reach
                          for t in partner))
        return near >= 0.5 * n

    def joinedByOthers(self, it, r, besides=None):
        """Whether copper of the same net that is not route r's touches track piece it
        (`besides`: a point, a pad's centre; copper that touches the piece only there, within
        two widths of it, does not count)."""
        own = set(r.items)
        geom = it.geom
        if besides is not None:
            geom = geom.difference(Point(besides).buffer(2 * it.width))
            if geom.is_empty:
                return False
        return any(o.iid not in own and o.net == it.net and o.kind in ("track", "via")
                   and o.geom.intersects(geom)
                   for o in self.sp.query(it.layers, it.geom.bounds))

    def underBody(self, item, layer):
        """Copper of a route that would sit under a module or antenna body."""
        win, mask = self.sp.rasterMask(item.geom)
        i0, j0, i1, j1 = win
        return bool((self.bodyKeep[layer, i0:i1, j0:j1] & mask).any()) if mask.size else False

    def matchPairs(self, partners, budgetFor, log):
        """Differential pairs whose two nets differ in length by more than their skew
        budget: the shorter net is lengthened with serpentines to match. A pair that is
        off by far more than its budget took two different paths; that is left for the
        reviewer rather than hidden under a wall of bumps. Without a skew rule only
        point-to-point pairs are matched: a branch adds to a net's length, not to the
        pair's (budgetFor returns (mm, fromRule))."""
        for a, b in sorted(partners.items()):
            if a > b or a not in self.netId or b not in self.netId:
                continue
            budget, fromRule = budgetFor(a)
            la, lb = self.netLength(a), self.netLength(b)
            skew = abs(la - lb)
            if skew <= budget:
                continue
            if not fromRule and max(len(self.m.nets.get(a, ())), len(self.m.nets.get(b, ()))) > 2:
                # a net with branches (a test point, a second load): its total length is not
                # the length along the pair, so there is nothing to match against
                log(f"length match {a}/{b}: skew {skew:.2f} mm left alone (no skew rule; the "
                    f"nets branch)")
                continue
            if not fromRule and skew > max(4 * budget, 5.0):
                log(f"length match {a}/{b}: skew {skew:.2f} mm left alone (no skew rule; the two "
                    f"nets took different paths)")
                continue
            short = a if la < lb else b
            conns = sorted({id(rt.conn): rt.conn for rt in self.routes.values()
                            if rt.conn.net == short and rt.conn.b is not None}.values(),
                           key=lambda c: -self.routeCost(c.rid)[0])
            added, want = 0.0, skew - budget * 0.5
            for c in conns:
                if want - added <= 0.05:
                    break
                w = self.ruleForConn(c).width
                added += self.lengthen(c, want - added, max(1.5, 6 * w))
            after = abs(self.netLength(a) - self.netLength(b))
            log(f"length match {a}/{b}: skew {skew:.2f} -> {after:.2f} mm (budget {budget:.2f})")

    # ---- power copper ------------------------------------------------------------------
    def padUnder(self, net, layer, p):
        nid = self.netId[net]
        for it in self.sp.query([layer], (p[0], p[1], p[0], p[1])):
            if it.kind == "pad" and it.net == nid and it.geom.buffer(1e-3).contains(Point(p)):
                return it.pad
        return None

    def fatten(self, nets, widths=(2.0, 1.6, 1.3, 1.0, 0.8, 0.6)):
        """Power copper the way a person lays it with tracks: each run of a route (its
        stretch on one layer) widened as one, to the widest width that fits along all of it,
        so a trunk keeps one width from via to via (no neck where the room runs out). No
        run is wider than the route's longest run (no stub fatter than its trunk), and a tap
        no wider than the copper it joins. Where a run lands on a pad narrower than its
        width it necks to the pad's size for the last stretch only, and no track covers a
        GND pad's thermal spokes. Trunks (routes that carry a planned current) go first."""
        grown = 0
        routes = sorted((r for r in self.routes.values() if r.conn.net in nets),
                        key=lambda r: (-r.conn.amps, r.rid))
        for r in routes:
            runs = self.runsOf(r)
            if not runs:
                continue
            cap = max(widths) if r.conn.trunk else self.joinedWidth(r)
            fits = []
            for run in runs:
                now = max(self.sp.items[r.items[i]].width for i in run)
                fit = next(((w, plan) for w in widths if now + 1e-6 < w <= cap + 1e-6
                            for plan in [self.widenPlan(r, run, w)] if plan is not None), (now, None))
                fits.append((sum(math.dist(*self.sp.items[r.items[i]].pts) for i in run), now, fit))
            trunk = max(fits, key=lambda f: f[0])[2][0]
            new = {}
            for run, (_, now, (w, plan)) in zip(runs, fits):
                if plan is not None and w > trunk + 1e-6:
                    w = max((x for x in widths if now + 1e-6 < x <= trunk + 1e-6), default=None)
                    plan = self.widenPlan(r, run, w) if w is not None else None
                if plan is not None:
                    new.update(plan)
                    grown += 1
            self.swapTracks(r, new)
        return grown

    SHORT_FLAT_MM = 0.4   # a flat this short between two bends reads as part of one corner
    MAX_CUTS = 50         # corners cut per route at most

    def chamferCorners(self):
        """Right-angle corners cut the way a person draws them, with two 45-degree bends: a
        square corner gets a diagonal across it, and a V of two diagonals (or two diagonals
        with a stub of a flat between them) gets a straight across its point, as deep into
        the corner as clearance allows. Corners on pads, vias or where other copper of the
        net joins are left alone. Returns the number of corners cut."""
        cut = 0
        for r in list(self.routes.values()):
            if r.paired or r.conn.kind not in ("sig", "pwr"):
                continue
            for _ in range(self.MAX_CUTS):   # each cut shortens the route, so this ends
                if not self.cornerToCut(r):
                    break
                cut += 1
        return cut

    def cornerToCut(self, r):
        """Find and cut one right-angle corner of route r: True, or None when there is
        none left that can be cut."""
        sp = self.sp
        tracks = [(idx, sp.items[iid]) for idx, iid in enumerate(r.items) if sp.items[iid].kind == "track"]
        ends = {}
        for idx, t in tracks:
            for p in t.pts:
                ends.setdefault((t.layers[0], p), []).append(idx)
        skip = r.uncuttable = getattr(r, "uncuttable", set())
        for (layer, X), idxs in ends.items():
            if len(idxs) != 2 or (layer, X) in skip or not self.freeJoint(r, layer, X):
                continue
            a, b = (sp.items[r.items[i]] for i in idxs)
            if a.width != b.width:
                continue
            A0 = a.pts[0] if a.pts[1] == X else a.pts[1]     # far end of leg a
            B1 = b.pts[0] if b.pts[1] == X else b.pts[1]
            legs = [(idxs[0], A0), (idxs[1], B1)]
            # a stub of a flat between two bends: the corner is the two legs beyond it
            for k in (0, 1):
                i, far = legs[k]
                if math.dist(X, far) < self.SHORT_FLAT_MM:
                    nxt = [j for j in ends.get((layer, far), []) if j != i]
                    if len(nxt) == 1 and self.freeJoint(r, layer, far):
                        c = sp.items[r.items[nxt[0]]]
                        if c.width == a.width:
                            legs[k] = (i, far, nxt[0], c.pts[0] if c.pts[1] == far else c.pts[1])
            P = legs[0][-1]
            Q = legs[1][-1]
            pA = legs[0][1] if len(legs[0]) == 4 else X       # where leg A's line ends
            pB = legs[1][1] if len(legs[1]) == 4 else X
            u = self.unit(P, pA)
            v = self.unit(pB, Q)
            if abs(u[0] * v[0] + u[1] * v[1]) > 1e-6:          # not a right angle
                continue
            apex = self.lineMeet(P, u, Q, v)
            if apex is None:
                continue
            dmax = min(math.dist(P, apex), math.dist(apex, Q))
            if dmax < 2 * a.width:
                skip.add((layer, X))
                continue
            used = {legs[0][0], legs[1][0]} | {leg[2] for leg in legs if len(leg) == 4}
            if self.tappedBetween(r, [r.items[i] for i in used], (P, Q)):
                skip.add((layer, X))
                continue
            done = False
            for f in (1.0, 0.75, 0.5, 0.35, 0.25):
                d = dmax * f
                if d < 2 * a.width:
                    break
                c1 = (round(apex[0] - u[0] * d, 4), round(apex[1] - u[1] * d, 4))
                c2 = (round(apex[0] + v[0] * d, 4), round(apex[1] + v[1] * d, 4))
                pts = [P, c1, c2, Q]
                pts = [q for k, q in enumerate(pts) if k == 0 or math.dist(q, pts[k - 1]) > 1e-3]
                made = [self.trackItem(r.conn.net, layer, p, q, a.width, a.clearance, r.rid)
                        for p, q in zip(pts, pts[1:])]
                # only a cut that shortens the route: a corner of two legs past a flat can
                # otherwise come back longer, and be cut again for ever
                old = sum(math.dist(*self.sp.items[r.items[i]].pts) for i in used)
                if sum(math.dist(p, q) for p, q in zip(pts, pts[1:])) > old - 1e-3:
                    continue
                if any(self.check(it, ignore=tuple(r.items[i] for i in used)) for it in made):
                    continue
                self.replaceTracks(r, used, made)
                done = True
                break
            if done:
                return True
            skip.add((layer, X))
        return None

    def tappedBetween(self, r, iids, keep):
        """Whether copper of r's net that is not r's own touches these tracks of r anywhere
        but at the points in `keep` (a tap that ends on a leg a corner cut would move: on
        the lte-tracker v3 board, seed 1, a +1V8 tap left dangling under a cut V)."""
        mine = set(r.items)
        nid = self.netId[r.conn.net]
        for iid in iids:
            it = self.sp.items[iid]
            geom = it.geom.difference(unary_union([Point(p).buffer(it.width) for p in keep]))
            if geom.is_empty:
                continue
            for o in self.sp.query(it.layers, it.geom.bounds):
                if o.net == nid and o.iid not in mine and o.kind in ("track", "via") \
                        and o.geom.intersects(geom):
                    return True
        return False

    def freeJoint(self, r, layer, p):
        """A bend of route r that is not on a pad or via and where no other copper of its
        net joins."""
        nid = self.netId[r.conn.net]
        mine = set(r.items)
        for it in self.sp.query([layer], (p[0], p[1], p[0], p[1])):
            if it.net != nid or (it.iid in mine and it.kind == "track"):
                continue
            if it.geom.distance(Point(p)) <= 1e-3:
                return False
        return True

    @staticmethod
    def lineMeet(P, u, Q, v):
        """Where the line from P along u meets the line through Q along v."""
        det = u[0] * (-v[1]) - u[1] * (-v[0])
        if abs(det) < 1e-9:
            return None
        t = ((Q[0] - P[0]) * (-v[1]) - (Q[1] - P[1]) * (-v[0])) / det
        return (P[0] + u[0] * t, P[1] + u[1] * t)

    def replaceTracks(self, r, used, made):
        """Swap the tracks at these indices of r.items for new ones."""
        sp = self.sp
        keep = [iid for i, iid in enumerate(r.items) if i not in used]
        for i in used:
            iid = r.items[i]
            net = sp.items[iid].net
            sp.remove(iid)
            self.netItems[net].discard(iid)
        for it in made:
            sp.add(it)
            self.netItems[it.net].add(it.iid)
            keep.append(it.iid)
        r.items = keep

    def runsOf(self, r):
        """A route's tracks as runs: indices into r.items, one list per stretch of joined
        track on one layer."""
        idx = [i for i, iid in enumerate(r.items) if self.sp.items[iid].kind == "track"]
        parent = {i: i for i in idx}

        def find(i):
            while parent[i] != i:
                parent[i] = parent[parent[i]]
                i = parent[i]
            return i
        for x in idx:
            for y in idx:
                a, b = self.sp.items[r.items[x]], self.sp.items[r.items[y]]
                if x < y and a.layers == b.layers and any(math.dist(p, q) < 1e-3 for p in a.pts for q in b.pts):
                    parent[find(x)] = find(y)
        runs = {}
        for i in idx:
            runs.setdefault(find(i), []).append(i)
        return list(runs.values())

    def joinedWidth(self, r):
        """The widest track of the net, not this route's, that this route's tracks or end
        pads touch (a tap's trunk); unlimited when there is none."""
        mine = set(r.items)
        best = 0.0
        for pad in (r.conn.a, r.conn.b):
            if pad is None or not hasattr(pad, "poly"):
                continue
            for l in pad.layers:
                for it in self.sp.query([l], pad.poly.bounds):
                    if it.kind == "track" and it.net == self.netId[r.conn.net] and it.iid not in mine \
                            and it.geom.intersects(pad.poly):
                        best = max(best, it.width)
        for iid in r.items:
            t = self.sp.items[iid]
            if t.kind != "track":
                continue
            for p in t.pts:
                for it in self.sp.query(list(t.layers), (p[0], p[1], p[0], p[1])):
                    if it.kind == "track" and it.net == t.net and it.iid not in mine \
                            and it.geom.distance(Point(p)) <= 1e-3:
                        best = max(best, it.width)
        return best if best > 0 else float("inf")

    def widenPlan(self, r, run, w):
        """The tracks of one run of route r at width w ({index in r.items: new items}), or
        None if any of them does not fit. A track that ends on a pad narrower than w keeps
        to the pad's size for its last neckMm past the pad's edge."""
        sp = self.sp
        new = {}
        for idx in run:
            it = sp.items[r.items[idx]]
            layer = it.layers[0]
            a, b = it.pts
            L = math.dist(a, b)
            necks = []    # (end, how far from it, width)
            for end in (a, b):
                pad = self.padUnder(r.conn.net, layer, end)
                if pad is None:
                    continue
                minx, miny, maxx, maxy = pad.poly.bounds
                size = max(maxx - minx, maxy - miny)
                if max(it.width, size) < w - 1e-6:
                    necks.append((end, size / 2 + self.k.neckMm, max(it.width, size)))
            if not necks:
                pieces = [(a, b, w)]
            elif L <= sum(n[1] for n in necks) + 0.2:
                pieces = [(a, b, min(n[2] for n in necks))]
            else:
                at = lambda d: (round(a[0] + (b[0] - a[0]) * d / L, 4), round(a[1] + (b[1] - a[1]) * d / L, 4))
                cuts = [a, b]
                width = {}
                for end, reach, nw in necks:
                    cuts.insert(1 if end == a else len(cuts) - 1, at(reach if end == a else L - reach))
                    width[end] = nw
                pieces = [(p, q, width.get(p, width.get(q, w))) for p, q in zip(cuts, cuts[1:])]
            made = []
            for p, q, wd in pieces:
                cand = self.trackItem(r.conn.net, layer, p, q, wd, it.clearance, r.rid)
                if self.check(cand):
                    return None
                wwin, mask = sp.rasterMask(cand.geom)
                i0, j0, i1, j1 = wwin
                if mask.size and (self.thermalCost[layer, i0:i1, j0:j1][mask] > 0).any():
                    return None
                made.append(cand)
            new[idx] = made
        return new

    def swapTracks(self, r, new):
        """Replace tracks of route r ({index in r.items: new items}), keeping the order."""
        if not new:
            return
        sp = self.sp
        items = []
        for idx, iid in enumerate(r.items):
            if idx not in new:
                items.append(iid)
                continue
            net = sp.items[iid].net
            sp.remove(iid)
            self.netItems[net].discard(iid)
            for cand in new[idx]:
                sp.add(cand)
                self.netItems[cand.net].add(cand.iid)
                items.append(cand.iid)
        r.items = items

    # ---- plane stitching ----------------------------------------------------------------
    def stitchMask(self, net=None, padGap=None):
        """Cells where a plane via may go, judged on the current board (padGap: bare board
        to every pad, stitchPadGapMm unless given)."""
        sp, k = self.sp, self.k
        net = net or self.gnd
        rule = self.rules[net]
        nid = self.netId[net]
        win = (0, 0, sp.H, sp.W)
        rv = rule.viaDia / 2
        m = k.margin
        ok = sp.foreignDist(nid, None, win, reach=0) >= rv + max(rule.clearance, 0.25) + m
        ok &= ~sp.viaKeep & ~self.ruleAreas
        ok &= self.padEdgeDist >= rv + max(k.stitchPadGapMm if padGap is None else padGap, k.viaPadFloorMm) + sp.g
        ok &= self.holeDist >= rule.viaDrill / 2 + self.m.minHoleToHole + m
        ok &= sp.maskDist(sp.viaAt, win, reach=0, pred=lambda a: a != 0) >= rule.viaDrill + 0.6
        return ok

    CONNECTOR_PREFIXES = {"J", "P", "CN", "CON", "X", "USB"}

    def isRingChip(self, pad):
        """A chip with a ring of pins: many pads, and not a connector (a connector's rows
        have no inside to put a via in)."""
        m = re.match(r"[A-Za-z]+", pad.ref)
        prefix = m.group(0).upper() if m else ""
        return len(self.padsOfRef.get(pad.ref, ())) > self.RING_PADS and prefix not in self.CONNECTOR_PREFIXES

    def isExposedPad(self, pad):
        """A chip's centre pad: inside its pin ring and large."""
        if not self.isRingChip(pad) or pad.poly.area < 1.0:
            return False
        if pad.ref not in self.hulls:
            self.hulls[pad.ref] = unary_union([q.poly for q in self.padsOfRef[pad.ref]]).convex_hull
        return self.hulls[pad.ref].buffer(-0.3).contains(Point(pad.center))

    def routeToPour(self, conn, target, winPads=(1.0, 2.5, 5.0)):
        """Join a pad the pour does not reach to `target` (board raster of stitched pour on
        the pad's layer) with a short track on that layer. True when done."""
        sp = self.sp
        layer = conn.a.side
        rule = self.ruleForConn(conn)
        srcItems = self.padItems(conn.a)
        if not srcItems:
            return False
        for wp in winPads:
            win = sp.winFor(conn.a.poly.bounds, wp)
            i0, j0, i1, j1 = win
            cost, viaok, wideOk, _ = self.buildCost(conn, rule, win, [layer], srcItems, [], False, 0.0)
            src = self.endpointCells(srcItems, [layer], win, cost)
            dst = target[i0:i1, j0:j1][None] & (cost >= 0) & ~src
            if not src.any() or not dst.any():
                continue
            cells, _ = self.runKernel(conn, cost, np.zeros_like(viaok), wideOk,
                                      np.flatnonzero(src).astype(np.int32), dst.astype(np.uint8), None,
                                      win, [layer], None, False)
            if cells is None:
                continue
            res = dict(cells=cells, terminalVia=False, srcItems=srcItems, dstItems=[], rule=rule, win=win)
            items = self.buildItems(conn, res, self.nextRid)
            if not items or any(self.check(it) for it in items):
                continue
            r = self.commit(conn, res, items)
            r.nodes.append(("plane", conn.net))   # the pour it reaches is stitched to the plane
            return True
        return False

    def viaInPad(self, conn):
        """A plane via inside the (exposed) pad itself. True when one fits."""
        pad, net = conn.a, conn.net
        rule = self.rules[net]
        room = pad.poly.buffer(-(rule.viaDia / 2 + 0.05))
        if room.is_empty:
            return False
        minx, miny, maxx, maxy = room.bounds
        pts = [pad.center] + [(x, y) for x in np.arange(minx, maxx + 1e-9, 0.2)
                              for y in np.arange(miny, maxy + 1e-9, 0.2) if room.contains(Point(x, y))]
        pts.sort(key=lambda p: math.dist(p, pad.center))
        own = {it.iid for it in self.padItems(pad)}
        for pt in pts[:40]:
            if not room.contains(Point(pt)):
                continue
            rid = self.nextRid
            via = self.viaItem(net, pt, rule, rid)
            if not self.viaPadOk(pt, rule.viaDia / 2, floorOnly=True) or self.check(via, ignore=own):
                continue
            self.nextRid += 1
            self.sp.add(via)
            self.netItems.setdefault(via.net, set()).add(via.iid)
            self.routes[rid] = Route(rid, conn, [via.iid], [("pad", pad.pid), ("plane", net)], set())
            conn.routed, conn.rid = True, rid
            return True
        return False

    def placePlaneVia(self, pts, net=None):
        """Put a plane via at the first of pts that passes the exact check."""
        sp = self.sp
        net = net or self.gnd
        rule = self.rules[net]
        nid = self.netId[net]
        for pt in pts:
            rid = self.nextRid
            via = self.viaItem(net, pt, rule, rid)
            if self.check(via):
                continue
            self.nextRid += 1
            via.route = rid
            sp.add(via)
            self.netItems.setdefault(nid, set()).add(via.iid)
            self.routes[rid] = Route(rid, Conn(0, net, None, None, "stitch"), [via.iid],
                                     [("plane", net)], set())
            return pt
        return None

    def nearestOk(self, ok, x, y, radiusMm, n=6, minMm=0.0):
        """Up to n legal cells nearest to (x, y), within radiusMm (and at least minMm)."""
        sp = self.sp
        i, j = sp.toCell(x, y)
        r = int(radiusMm / sp.g)
        a0, b0 = max(i - r, 0), max(j - r, 0)
        sub = ok[a0:i + r + 1, b0:j + r + 1]
        if not sub.any():
            return []
        ii, jj = np.nonzero(sub)
        d = (ii + a0 - i) ** 2 + (jj + b0 - j) ** 2
        keep = (d <= r * r) & (d >= (minMm / sp.g) ** 2)
        ii, jj, d = ii[keep], jj[keep], d[keep]
        return [sp.toMm(ii[x] + a0, jj[x] + b0) for x in np.argsort(d)[:n]]

    def returnVias(self, net=None, reach=1.5, placeMm=2.0, ownOnly=True):
        """A plane via next to every signal via that has none within reach (placed within
        placeMm, as near as the pad gap allows): the return current of a track that changes
        layers changes planes there too. ownOnly: only beside the vias this run laid (the
        designer's vias are theirs)."""
        sp = self.sp
        net = net or self.gnd
        ok = self.stitchMask(net)
        nid = self.netId[net]
        gnd = [it.pts[0] for it in sp.items.values() if it.kind == "via" and it.net == nid]
        added = 0
        for it in list(sp.items.values()):
            if it.kind != "via" or it.net == nid or (ownOnly and it.route not in self.routes):
                continue
            x, y = it.pts[0]
            if any(math.dist(g, (x, y)) <= reach for g in gnd):
                continue
            pt = self.placePlaneVia(self.nearestOk(ok, x, y, placeMm, minMm=0.0), net)
            if pt is not None:
                gnd.append(pt)
                i, j = sp.toCell(*pt)
                r = int(0.9 / sp.g)
                ok[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1] = False
                added += 1
        return added

    def viaSpacing(self, items):
        """Hole-to-hole between the vias of one new route (the search cannot see its own)."""
        vias = [it for it in items if it.kind == "via"]
        out = []
        for i, a in enumerate(vias):
            for b in vias[i + 1:]:
                d = math.dist(a.pts[0], b.pts[0]) - a.drill / 2 - b.drill / 2
                if d < self.m.minHoleToHole + 1e-4:
                    out.append((b.pts[0], a.drill / 2 + b.drill / 2 + self.m.minHoleToHole + 0.05))
        return out

    # ---- one connection ----------------------------------------------------------------
    def route(self, conn, layers, winPads=(2.0, 6.0, 25.0), negotiate=False, viaMm=None):
        """Route conn; returns ('ok', route) | ('fail', None) | ('conflict', victims). A
        plane fanout that does not fit at its pad's width, or a power link that does not fit
        necked to its pads' width, is tried once more thin (signal width)."""
        st, payload = self.routeOnce(conn, layers, winPads, negotiate, viaMm)
        if st == "fail" and not conn.thin:
            wide = self.ruleForConn(conn)
            conn.thin = True
            if self.ruleForConn(conn) != wide:
                st, payload = self.routeOnce(conn, layers, winPads, negotiate, viaMm)
            else:
                conn.thin = False   # nothing thinner to try
        return st, payload

    def routeOnce(self, conn, layers, winPads, negotiate, viaMm):
        if self.connected(conn):
            conn.routed = True
            return "ok", None
        mate = conn.pairMate
        if mate is not None and not negotiate and not mate.routed and not self.connected(mate) \
                and (self.routePair(conn, mate, layers, winPads, viaMm)
                     or self.routePairNudged(conn, mate, layers, winPads, viaMm)):
            return "ok", self.routes[conn.rid]
        self.forbidVias = []
        for extra in (0.0, 0.03, 0.03):
            for wp in winPads:
                res = self.search(conn, layers, wp, negotiate=negotiate, extraMargin=extra, viaMm=viaMm)
                if res is not None or self.walledIn:
                    break
            if res is None:
                return "fail", None
            t0 = time.perf_counter()
            rid = self.nextRid
            items = self.buildItems(conn, res, rid)
            bad = set()
            for it in items:
                for o in self.check(it):
                    bad.add(o)
            selfBad = self.viaSpacing(items)
            self.stats["commitS"] += time.perf_counter() - t0
            if selfBad:
                self.forbidVias += selfBad
                continue
            if not bad:
                return "ok", self.commit(conn, res, items)
            soft = self.softPieces
            victims = {o.route for o in bad if o.kind in ("track", "via") and (o.route > 0 or o.route in soft)}
            fixedHit = [o for o in bad if o.kind not in ("track", "via") or (o.route < 0 and o.route not in soft)]
            if negotiate and victims and not fixedHit:
                return "conflict", (res, items, victims)
            if negotiate and self.k.nudge and fixedHit and all(o.kind in ("track", "via") for o in fixedHit):
                pieces = {o.route for o in fixedHit}
                if len(pieces) <= self.k.nudgeMaxPieces and all(self.nudgeable(r) for r in pieces) \
                        and (conn.cid, frozenset(pieces)) not in self.nudgeRefused:
                    return "nudge", (res, items, victims, pieces)
            # raster error against fixed copper: retry with a wider margin
        return "fail", None
