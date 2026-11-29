"""The C side: A* search and an exact distance transform, built on first use."""
import ctypes
import os
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def _load():
    src = os.path.join(HERE, "astar.c")
    out = os.path.join(HERE, "build", "libastar.so")
    if not os.path.exists(out) or os.path.getmtime(out) < os.path.getmtime(src):
        os.makedirs(os.path.dirname(out), exist_ok=True)
        subprocess.check_call(["cc", "-O3", "-shared", "-fPIC", "-o", out, src])
    k = ctypes.CDLL(out)
    P = ctypes.c_void_p
    k.astar.restype = ctypes.c_int
    k.astar.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, ctypes.c_float, P, P, P,
                        ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float,
                        ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int, P, ctypes.c_int,
                        ctypes.c_int64, P, P, ctypes.c_float, P]
    k.astarBounded.restype = ctypes.c_int
    k.astarBounded.argtypes = k.astar.argtypes + [P, P]
    k.leftBound.restype = ctypes.c_int
    k.leftBound.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, ctypes.c_float, ctypes.c_float, P, P, P]
    k.reach.restype = ctypes.c_int
    k.reach.argtypes = [ctypes.c_int, ctypes.c_int, ctypes.c_int, P, P, P, P, ctypes.c_int, P, ctypes.c_int,
                        ctypes.c_int, ctypes.c_int64, P]
    k.edt2d.restype = None
    k.edt2d.argtypes = [P, ctypes.c_int, ctypes.c_int, P]
    F, I, L = ctypes.c_float, ctypes.c_int, ctypes.c_int64
    k.foreignDist.restype = I
    k.foreignDist.argtypes = [P, I, I, I, I, I, I, I, I, P, I, P, I, I, F, P, I, I, I, I]
    k.layerCost.restype = None
    k.layerCost.argtypes = [I, I, P, P, F, F, P, P, L, P, P, L, P, P, L, I, P, F, P, L, P, P, F, F, P, F, P, F,
                            F, P, P]
    k.minPositive.restype = F
    k.minPositive.argtypes = [P, L]
    k.edtCap.restype = None
    k.edtCap.argtypes = [P, ctypes.c_int, ctypes.c_int, ctypes.c_int, P]
    return k


kernel = _load()


MAX_CAP = 64    # cells; with a larger cap the full transform is the faster one


def edt(feature, cap=None):
    """Distance in cells from every cell to the nearest True cell of `feature`. cap (cells):
    the distance only has to be right up to `cap`; anything further reads cap + 1. Tests
    against a radius of at most `cap` come out the same, for much less work."""
    feat = np.ascontiguousarray(feature, dtype=np.uint8)
    out = np.empty(feat.shape, np.float32)
    if cap is not None and cap <= MAX_CAP:
        kernel.edtCap(feat.ctypes.data, feat.shape[0], feat.shape[1], int(cap), out.ctypes.data)
    else:
        kernel.edt2d(feat.ctypes.data, feat.shape[0], feat.shape[1], out.ctypes.data)
    return np.sqrt(out, out=out)


def edtNear(feature, cap=None):
    """edt(feature, cap) for a feature that covers little of its array (a pad, a few vias):
    only the box within `cap` of the features is worked on; outside it reads cap + 1."""
    if cap is None:
        return edt(feature)
    rows = np.flatnonzero(feature.any(axis=1))
    out = np.full(feature.shape, cap + 1, np.float32)
    if rows.size == 0:
        return out
    cols = np.flatnonzero(feature.any(axis=0))
    i0, i1 = max(rows[0] - cap - 1, 0), rows[-1] + cap + 2
    j0, j1 = max(cols[0] - cap - 1, 0), cols[-1] + cap + 2
    out[i0:i1, j0:j1] = edt(feature[i0:i1, j0:j1], cap)
    return out
