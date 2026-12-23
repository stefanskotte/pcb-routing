"""Planar 45-degree fan between two parallel connector rows. Plain Python; y up; millimetres.

A row of source pins at y = y0 feeds targets below it in the same left-to-right order. Every trace leaves its pin
straight down, runs a 45-degree diagonal, then a horizontal lane if the sideways offset needs one, and turns down on
its target's x through a chamfer. All diagonals start at the same height, so neighbours stay a full pin pitch apart
(0.7 of it, square to the trace); lanes are stacked with the outermost trace lowest, so nothing can cross.
"""
from __future__ import annotations

import math
from typing import List, Sequence, Tuple

Point = Tuple[float, float]
MIN_RUN = 0.6           # shortest straight run between two turns


def chamfer(corners: Sequence[Point], cuts: Sequence[float]) -> List[Point]:
    """An orthogonal polyline with each inner corner i cut by 45 degrees over cuts[i - 1] mm."""
    out = [corners[0]]
    for a, b, c, d in zip(corners, corners[1:], corners[2:], cuts):
        for p in (a, c):
            n = math.dist(b, p)
            out.append((b[0] + (p[0] - b[0]) * d / n, b[1] + (p[1] - b[1]) * d / n))
    return out + [corners[-1]]


def fan(xs: Sequence[float], ts: Sequence[float], y0: float, y_diag: float, y_lane: float, pitch: float, y_end: float,
        cut: float = 1.0) -> List[List[Point]]:
    """One polyline per trace from (xs[i], y0) to (ts[i], y_end).

    y_diag: where the diagonals start. y_lane: the lowest lane; lane n is n * pitch above it."""
    if any(b <= a for a, b in zip(xs, xs[1:])) or any(b <= a for a, b in zip(ts, ts[1:])):
        raise ValueError("sources and targets must be in the same order")
    right = [i for i in range(len(xs)) if ts[i] > xs[i]]            # moving right: the leftmost one lowest
    left = [i for i in range(len(xs)) if ts[i] <= xs[i]][::-1]      # moving left: the rightmost one lowest
    out: List[List[Point]] = [[] for _ in xs]
    for group in (right, left):
        for n, i in enumerate(group):
            d, lane = abs(ts[i] - xs[i]), y_lane + n * pitch
            room = y_diag - lane
            if d < 1e-6:
                out[i] = [(xs[i], y0), (xs[i], y_end)]
            elif d - room - cut < MIN_RUN:                          # one diagonal does it
                out[i] = [(xs[i], y0), (xs[i], y_diag), (ts[i], y_diag - d), (ts[i], y_end)]
            else:
                if room < MIN_RUN:
                    raise ValueError("no room for lane %d" % n)
                out[i] = chamfer([(xs[i], y0), (xs[i], lane), (ts[i], lane), (ts[i], y_end)], [room, cut])
    return out
