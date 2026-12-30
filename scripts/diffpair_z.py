#!/usr/bin/env python3
"""Impedance of an outer-layer (microstrip) pair or single track, from a 2D field solution. Needs numpy.

    python3 diffpair_z.py --h 0.0994 --er 4.1 --t 0.035 --w 0.12 --s 0.15            # one pair
    python3 diffpair_z.py --h 0.0994 --er 4.1 --t 0.035 --target 100 --s 0.15        # the width for a target
    python3 diffpair_z.py --h 0.0994 --er 4.1 --t 0.035 --w 0.15 --single

mm throughout. --mask is the solder mask's thickness (0 for none). A fab's own calculator decides before an order: this is for layout.
"""
import argparse
import math

import numpy as np


def cap(w, s, h, t, er, mask, em, single, d):
    """Capacitance per metre / eps0 of one track; pair in odd mode by a zero-volt wall in the middle (a magnetic wall for a single track)."""
    nw, ns, nh, nt = (max(1, round(v / d)) for v in (w / 2 if single else w, s / 2, h, t)); nm = round(mask / d)
    if single: ns = 0
    nx, ny = ns + nw + int(10 * h / d), nh + nt + int(9 * h / d)
    e = np.ones((ny, nx)); e[:nh] = er                                   # cells, row 0 on the ground plane
    if nm:
        e[nh:nh + nm] = em; x0, x1 = max(0, ns - nm), ns + nw + nm; e[nh:nh + nt + nm, x0:x1] = em
    v = np.zeros((ny + 1, nx + 1)); fix = np.zeros_like(v, bool)
    fix[0] = fix[-1] = True; fix[:, -1] = True
    if not single: fix[:, 0] = True
    v[nh:nh + nt + 1, ns:ns + nw + 1] = 1; fix[nh:nh + nt + 1, ns:ns + nw + 1] = True
    p = np.zeros((ny + 2, nx + 2)); p[1:-1, 1:-1] = e                    # a wall outside the grid carries nothing: magnetic wall at x = 0
    ne, nw_, se, sw = p[1:, 1:], p[1:, :-1], p[:-1, 1:], p[:-1, :-1]
    E, W, N, S = (ne + se) / 2, (nw_ + sw) / 2, (ne + nw_) / 2, (se + sw) / 2; tot = E + W + N + S
    i, j = np.indices(v.shape); om = 2 / (1 + math.sin(math.pi / max(v.shape))); last = 0
    free = [(~fix) & ((i + j) % 2 == k) for k in (0, 1)]

    def around():
        q = np.zeros_like(v); q[:, :-1] += E[:, :-1] * v[:, 1:]; q[:, 1:] += W[:, 1:] * v[:, :-1]; q[:-1] += N[:-1] * v[1:]; q[1:] += S[1:] * v[:-1]; return q
    for n in range(1, 6001):
        for f in free: v[f] += om * (around()[f] / tot[f] - v[f])
        if n % 100 == 0:
            c = float((v * (tot * v - around())).sum())                  # twice the field energy = C
            if abs(c - last) < 1e-6 * c: break
            last = c
    return c * (2 if single else 1)


def z(w, s, h, t, er, mask=0.015, em=3.8, single=False, d=None):
    d = d or h / 16
    c1, c0 = cap(w, s, h, t, er, mask, em, single, d), cap(w, s, h, t, 1, 0, 1, single, d)
    return (1 if single else 2) * 376.73 / math.sqrt(c1 * c0)


def width(target, s, h, t, er, lo=0.05, hi=0.6, **k):
    for _ in range(12):
        m = (lo + hi) / 2; lo, hi = (m, hi) if z(m, s, h, t, er, **k) > target else (lo, m)
    return (lo + hi) / 2


if __name__ == '__main__':
    a = argparse.ArgumentParser(); [a.add_argument('--' + n, type=float, default=v) for n, v in (('h', None), ('er', 4.1), ('t', 0.035), ('w', 0), ('s', 0.15), ('mask', 0.015), ('target', 0))]
    a.add_argument('--single', action='store_true'); a = a.parse_args(); k = dict(mask=a.mask, single=a.single)
    w = a.w or width(a.target, a.s, a.h, a.t, a.er, **k)
    print('w %.3f  s %s  ->  %.1f ohm' % (w, '-' if a.single else '%.3f' % a.s, z(w, a.s, a.h, a.t, a.er, **k)))
