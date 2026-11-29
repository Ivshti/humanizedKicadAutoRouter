"""The search kernel's helpers: the two-ended flood and the capped distance transform.

    kicad-python tests/test_kernel.py

The flood decides whether a search is worth running and whether a larger window could help.
A wrong "walled in" drops a connection that could have been routed, so the cases that must
NOT be called walled in are tested as well as the ones that must.
"""
import ctypes
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import native  # noqa: E402

MET, SRC_OUT, SRC_EDGE, DST_OUT, DST_EDGE, GAVE_UP = 1, 2, 4, 8, 16, 32
FAILS = []


def check(name, ok):
    print(("ok   " if ok else "FAIL ") + name)
    if not ok:
        FAILS.append(name)


def reach(cost, viaok, src, dst, tvia=None, openSides=15, maxVisit=0):
    cost = np.ascontiguousarray(cost, np.float32)
    L, H, W = cost.shape
    viaok = np.ascontiguousarray(viaok, np.uint8)
    idx = lambda cells: np.array([l * H * W + y * W + x for l, y, x in cells], np.int32)
    s, d = idx(src), idx(dst)
    if tvia is not None:
        tvia = np.ascontiguousarray(tvia, np.uint8)
    return native.kernel.reach(L, H, W, cost.ctypes.data, viaok.ctypes.data,
                               tvia.ctypes.data if tvia is not None else None,
                               s.ctypes.data, len(s), d.ctypes.data, len(d), openSides, maxVisit, None)


def boxed(H=40, W=60):
    """Two layers, all free, with a closed box of blocked cells around (10, 10) on layer 0
    and layer 1 blocked inside the box."""
    cost = np.ones((2, H, W), np.float32)
    cost[0, 5:16, 5] = cost[0, 5:16, 15] = cost[0, 5, 5:16] = cost[0, 15, 5:16] = -1
    cost[1, 5:16, 5:16] = -1
    return cost, np.zeros((H, W), np.uint8)


def checkForeignDist(rng):
    """The kernel's capped distance to foreign copper against the full transform."""
    from shapely.geometry import box
    from space import Space
    sp = Space(box(0, 0, 9, 7), 0.025, 0.02, 0.3, 0.2, 4)
    n = sp.occ.shape[0]
    for l in range(n):
        sp.occ[l] = np.where(rng.random((sp.H, sp.W)) < 0.002, rng.integers(-1, 6, (sp.H, sp.W)), 0)
        sp.fixed[l] = np.where(rng.random((sp.H, sp.W)) < 0.5, sp.occ[l], 0)
        sp.fine[l] = rng.random((sp.H, sp.W)) < 0.3
    good = True
    for win in ((40, 30, 200, 260), (0, 0, 90, 50), (sp.H - 70, sp.W - 120, sp.H, sp.W), (10, 10, 11, 300)):
        for layer in (0, n - 1, None):
            for only in (None, "fine", "coarse"):
                for nets in (None, (2, 4), (-1,), (1, 2, 3)):
                    for fixedOnly in (False, True):
                        kw = dict(fixedOnly=fixedOnly, nets=nets, only=only)
                        full = sp.foreignDist(3, layer, win, **kw)
                        capped = sp.foreignDist(3, layer, win, need=0.4, **kw)
                        close = full <= 0.4
                        good &= full.shape == capped.shape and np.array_equal(full[close], capped[close]) \
                            and bool((capped[~close] > 0.4).all())
    check("distance to foreign copper: the capped kernel pass equals the full transform up to what is needed", good)


def checkLayerCost(rng):
    """The kernel's one-pass layer cost against the same thing spelled out in numpy."""
    h, w, W = 70, 90, 130
    f32 = lambda a: np.ascontiguousarray(a, np.float32)
    mask = lambda p: np.ascontiguousarray(rng.random((h, w)) < p)
    board = lambda p: np.ascontiguousarray(rng.random((h + 5, W)) < p)
    good = True
    for case in range(40):
        dAll, dFix = f32(rng.random((h, w)) * 0.6), f32(rng.random((h, w)) * 0.6)
        neck, front, escape, nearPad = mask(0.2), mask(0.1), mask(0.3), mask(0.2)
        own, other, pair, inside = mask(0.2), mask(0.3), mask(0.1), mask(0.6)
        trackKeep, bodyKeep = board(0.1), board(0.2)
        hist = f32(np.where(rng.random((h + 5, W)) < 0.3, rng.random((h + 5, W)) * 3, 0))
        thermal = f32(np.where(rng.random((h + 5, W)) < 0.2, 2.0, 0))
        use = lambda: rng.random() < 0.5
        negotiate, plane, hard = use(), use(), use()
        useNeck, useFront, useHug, usePair, useInside = use(), use(), use(), use(), use()
        rW, rN, mult, soft = 0.32, 0.22, [1.0, 2.5][case % 2], 1.0 + 4.0 * 1.3 ** (case % 5)
        tk, bk, hi, th = trackKeep[2:2 + h, 7:7 + w], bodyKeep[2:2 + h, 7:7 + w], hist[2:2 + h, 7:7 + w], thermal[2:2 + h, 7:7 + w]
        # the reference
        nz = neck if useNeck else np.zeros((h, w), bool)
        wide = dAll >= rW
        ok = wide | (nz & (dAll >= rN))
        softCells = None
        if negotiate:
            okFix = (dFix >= rW) | (nz & (dFix >= rN))
            softCells = okFix & ~ok
            ok = okFix
            wide = dFix >= rW
        ok &= ~tk
        if useFront:
            ok &= ~front
        if not plane:
            ok &= ~(bk & ~escape)
            if hard:
                ok &= ~(th > 0) | nearPad
        c = np.full((h, w), mult, np.float32)
        c += hi
        if not plane:
            c += th
        if useHug:
            c[own] *= 0.55
            c[other & ~own] *= 0.8
        if usePair:
            c[pair] *= 0.3
        if useInside:
            c[~inside & ~escape] *= 3.0
        if softCells is not None:
            c[softCells] *= soft
        c[~ok] = -1
        # the kernel
        cost, wideOk = np.empty((h, w), np.float32), np.empty((h, w), bool)
        p = lambda a, on=True: a.ctypes.data if on else None
        native.kernel.layerCost(
            h, w, p(dAll), p(dFix, negotiate), rW, rN, p(neck, useNeck), tk.ctypes.data, W, p(front, useFront),
            p(bk, not plane), W, p(escape), p(th, not plane), W, int(hard and not plane), p(nearPad, hard and not plane),
            mult, hi.ctypes.data, W, p(own, useHug), p(other, useHug), 0.55, 0.8, p(pair, usePair), 0.3,
            p(inside, useInside), 3.0, soft, cost.ctypes.data, wideOk.ctypes.data)
        good &= np.array_equal(c, cost) and np.array_equal(wide, wideOk)
    check("a layer's cost raster: the kernel's one pass equals the numpy reference, bit for bit", good)


def checkLeftBound(rng):
    """The wall-aware estimate must never promise more than the cheapest path really costs
    (or a search using it would pass the better path by), and must not call a cell cut off
    that a search can leave."""
    k = native.kernel
    L, H, W = 2, 70, 110
    tooHigh = cutOff = found = sharper = 0
    for trial in range(60):
        cost = np.ones((L, H, W), np.float32)
        cost[rng.integers(L), :, :] *= [1.0, 2.5][trial % 2]            # one layer dearer
        for _ in range(4):   # strips of cheap cells, as beside existing tracks
            l, y, x = rng.integers(L), rng.integers(H), rng.integers(W - 40)
            cost[l, y:y + 2, x:x + 40] *= [0.55, 0.8][rng.integers(2)]
        for _ in range(12):   # walls with gaps
            l, y, x, n = rng.integers(L), rng.integers(H), rng.integers(W), rng.integers(10, 60)
            if rng.random() < 0.5:
                cost[l, y, x:x + n] = -1
            else:
                cost[l, y:y + n, x] = -1
        if trial % 3 == 0:
            cost[:, :, 50:53] = -1     # a wall right across both layers ...
            cost[trial % 2, 20:23, 50:53] = 1   # ... with one door
        cost = np.ascontiguousarray(cost)
        viaok = (rng.random((H, W)) < 0.02).astype(np.uint8) * rng.integers(1, 3, (H, W)).astype(np.uint8)
        target = np.zeros((L, H, W), np.uint8)
        ty, tx, tl = rng.integers(5, H - 5), rng.integers(60, W - 5), rng.integers(L)
        target[tl, ty:ty + 2, tx:tx + 3] = 1
        target &= (cost >= 0).astype(np.uint8)
        lowC = np.empty((L, (H + 7) // 8, (W + 7) // 8), np.float32)
        left = np.empty_like(lowC)
        assert k.leftBound(L, H, W, cost.ctypes.data, viaok.ctypes.data, 20.0, 100.0, target.ctypes.data,
                           lowC.ctypes.data, left.ctypes.data)
        out = np.empty(H * W * 2 + 16, np.int32)
        for _ in range(8):
            sl, sy, sx = rng.integers(L), rng.integers(H), rng.integers(0, 45)
            if cost[sl, sy, sx] < 0:
                continue
            src = np.array([sl * H * W + sy * W + sx], np.int32)
            # the cheapest path there is: no estimate, no turn costs
            n = k.astar(L, H, W, cost.ctypes.data, viaok.ctypes.data, 20.0, target.ctypes.data, None,
                        src.ctypes.data, 1, 0.0, 0.0, 0.0, 0, 0, 0, 0, out.ctypes.data, len(out), 10_000_000,
                        None, None, 100.0, None)
            bound = float(left[sl, sy // 8, sx // 8])
            if n <= 0:
                continue
            found += 1
            path = out[:n].tolist()
            real = 0.0
            for a, b in zip(path, path[1:]):
                if a // (H * W) != b // (H * W):
                    real += 100.0 if viaok.reshape(-1)[a % (H * W)] == 2 else 20.0
                else:
                    step = 1.0 if abs(a - b) in (1, W) else 1.41421356
                    real += step * 0.5 * float(cost.reshape(-1)[a] + cost.reshape(-1)[b])
            cutOff += bound >= 1e29
            tooHigh += bound > real * (1 + 1e-5) + 1e-3
            ys, xs = np.nonzero(target.any(axis=0))
            dx = max(xs.min() - sx, sx - xs.max(), 0)
            dy = max(ys.min() - sy, sy - ys.max(), 0)
            sharper += bound > 0.55 * (max(dx, dy) + 0.41421356 * min(dx, dy))
    check(f"the wall-aware estimate never exceeds the cheapest path's cost ({found} paths)", found > 150 and tooHigh == 0)
    check("and never calls a cell cut off that has a path", cutOff == 0)
    check(f"and is above the octile estimate where walls or dear cells are in the way ({sharper} of {found})",
          sharper > found // 4)


def main():
    cost, via = boxed()
    f = reach(cost, via, [(0, 10, 10)], [(0, 30, 40)])
    check("a boxed-in source: no path, the source side ran out away from every edge",
          not f & MET and f & SRC_OUT and not f & SRC_EDGE)
    f = reach(cost, via, [(0, 30, 40)], [(0, 10, 10)])
    check("a boxed-in target: no path, the target side ran out away from every edge",
          not f & MET and f & DST_OUT and not f & DST_EDGE)
    cost2 = cost.copy()
    cost2[0, 10, 15] = 1
    check("a gap in the box: the ends meet", reach(cost2, via, [(0, 10, 10)], [(0, 30, 40)]) & MET)
    via2 = via.copy()
    via2[10, 10] = 1
    cost3 = cost.copy()
    cost3[1, 10, 10:30] = 1   # a way out on the other layer, reached by a via inside the box
    via2[10, 29] = 1
    check("a via out of the box: the ends meet", reach(cost3, via2, [(0, 10, 10)], [(0, 30, 40)]) & MET)
    check("the same without the via: no path", not reach(cost3, via, [(0, 10, 10)], [(0, 30, 40)]) & MET)
    # a wall across the window: no path here, but both sides reach the window's edge, so a
    # larger window may get round it: neither side may be called walled in
    wall = np.ones((1, 40, 60), np.float32)
    wall[0, :, 30] = -1
    f = reach(wall, np.zeros((40, 60), np.uint8), [(0, 20, 10)], [(0, 20, 50)])
    check("a wall across the window: no path, and both sides reach an edge (not walled in)",
          not f & MET and f & SRC_EDGE and f & DST_EDGE)
    # the same wall when the window already is the whole board: the edges are not open
    f = reach(wall, np.zeros((40, 60), np.uint8), [(0, 20, 10)], [(0, 20, 50)], openSides=0)
    check("the same on a window that cannot grow: walled in", not f & MET and not f & (SRC_EDGE | DST_EDGE)
          and f & (SRC_OUT | DST_OUT))
    # a pocket open only to one window edge: walled in only if that edge cannot move
    pocket = np.ones((1, 40, 60), np.float32)
    pocket[0, 0:10, 20] = pocket[0, 0:10, 30] = pocket[0, 10, 20:31] = -1
    f = reach(pocket, np.zeros((40, 60), np.uint8), [(0, 5, 25)], [(0, 30, 50)])
    check("a pocket open to the top edge: the source side reaches it (not walled in)",
          not f & MET and f & SRC_EDGE)
    f = reach(pocket, np.zeros((40, 60), np.uint8), [(0, 5, 25)], [(0, 30, 50)], openSides=14)
    check("the same pocket against the board's own top edge: walled in",
          not f & MET and f & SRC_OUT and not f & SRC_EDGE)
    # a plane connection: any via cell under the plane ends it, and there are no target cells
    tv = np.zeros((40, 60), np.uint8)
    tv[30, 40] = 1
    v = np.zeros((40, 60), np.uint8)
    v[30, 40] = 1
    open1 = np.ones((1, 40, 60), np.float32)
    check("a plane connection with a via site in reach: joinable", reach(open1, v, [(0, 10, 10)], [], tvia=tv) & MET)
    f = reach(cost[:1], v, [(0, 10, 10)], [], tvia=tv)
    check("a plane connection from inside the box: no path, source walled in",
          not f & MET and f & SRC_OUT and not f & SRC_EDGE)
    f = reach(open1, np.zeros((40, 60), np.uint8), [(0, 10, 10)], [], tvia=tv)
    check("a plane connection with no via site in the window: no path, but the source reaches an edge",
          not f & MET and f & SRC_EDGE)
    big = np.ones((1, 200, 200), np.float32)
    big[0, :, 100] = -1
    f = reach(big, np.zeros((200, 200), np.uint8), [(0, 100, 50)], [(0, 100, 150)], maxVisit=500)
    check("a flood cut short says only that it was cut short", f == GAVE_UP)
    f = reach(cost, via, [(0, 10, 10)], [(0, 30, 40)], maxVisit=500)
    check("a small boxed-in end is found within the limit", not f & (MET | GAVE_UP) and f & SRC_OUT and not f & SRC_EDGE)
    check("no source cells at all: the source side has run out", reach(open1, v, [], [(0, 5, 5)]) & SRC_OUT)

    rng = np.random.default_rng(7)
    good = True
    for H, W, dens, cap in ((60, 90, 0.01, 5), (200, 300, 0.002, 13), (300, 200, 0.0005, 36), (40, 40, 0.0, 8),
                            (9, 400, 0.01, 20)):
        feat = rng.random((H, W)) < dens
        full, capped, near = native.edt(feat), native.edt(feat, cap), native.edtNear(feat, cap)
        close = full <= cap
        good &= np.array_equal(full[close], capped[close]) and bool((capped[~close] > cap).all())
        good &= np.array_equal(full[close], near[close]) and bool((near[~close] > cap).all())
    check("the capped distance transforms equal the full one up to the cap, and read further beyond it", good)
    checkForeignDist(rng)
    checkLayerCost(rng)
    checkLeftBound(rng)
    if FAILS:
        sys.exit(f"FAILED: {FAILS}")
    print("PASS: flood, capped distance transforms, cost raster and wall-aware estimate")


if __name__ == "__main__":
    main()
