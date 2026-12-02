# SPDX-License-Identifier: GPL-2.0-or-later
"""Sparse cubic Bézier fits for surface guides. Mesh subdivision counts are independent."""
from hashlib import blake2s

import numpy as np
from mathutils import Vector


def sample(points, u):
    position = min(1., max(0., u)) * (len(points)-1)
    i = min(int(position), len(points)-2)
    return points[i].lerp(points[i+1], position-i)


def signature(points):
    # Older draft tools operate on sampled positions (smooth, weld, offset).
    # Never resurrect handles from before one of those edits.
    return blake2s(np.asarray(points, dtype="<f4").tobytes(), digest_size=8).hexdigest()


def fit(points):
    xyz = np.asarray(points, dtype=float)
    length = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    if length[-1] < 1e-10:
        return [Vector(xyz[0])] * 4
    # Equal arc-length samples give slow and fast tablet strokes equal weight.
    grid = np.linspace(0., length[-1], 65)
    data = np.column_stack([np.interp(grid, length, col) for col in xyz.T])
    tolerance = .022 * length[-1]

    def segment(lo, hi):
        pts = data[lo:hi+1]
        t = np.linspace(0., 1., len(pts))[:, None]
        a, b = pts[0], pts[-1]
        weights = np.hstack((3*(1-t)**2*t, 3*(1-t)*t**2))
        baseline = (1-t)*a + t*b
        shifts = np.linalg.lstsq(weights, pts-baseline, rcond=None)[0]
        handles = (a, (2*a+b)/3 + shifts[0], (a+2*b)/3 + shifts[1], b)
        residual = np.linalg.norm(baseline + weights@shifts - pts, axis=1)
        # Keep a small support interval on both sides of a split.
        split = 3 + np.argmax(residual[3:-3]) if len(pts)>=7 else None
        error = residual[split] if split is not None else 0.
        return lo, hi, handles, error, lo+split if split is not None else None

    pieces = [segment(0, len(data)-1)]
    while len(pieces) < 4:
        idx = max(range(len(pieces)), key=lambda i: pieces[i][3])
        lo, hi, _, error, split = pieces[idx]
        if error <= tolerance:
            break
        pieces[idx:idx+1] = [segment(lo, split), segment(split, hi)]
    return [Vector(p) for i, part in enumerate(pieces) for p in part[2][int(i>0):]]


def polygon(line):
    if line.get('bezier') and line.get('fit_signature') == signature(line['points']):
        return list(map(Vector, line['bezier']))
    return fit(line['points'])


def controls(line):
    poly = polygon(line)
    spans = (len(poly)-1)//3
    handles = {(i, 0): poly[3*i] for i in range(spans+1)}
    for i in range(spans):
        handles[i, 1], handles[i+1, -1] = poly[3*i+1:3*i+3]
    return spans, handles


def evaluate(line, poly, surface):
    points = []
    for i in range(0, len(poly)-1, 3):
        a, b, c, d = poly[i:i+4]
        for j in range(int(i>0), 25):
            t = j/24
            co = (1-t)**3*a + 3*t*(1-t)**2*b + 3*t*t*(1-t)*c + t**3*d
            # Outer endpoints may be attached to exact mesh coordinates.
            if (i or j) and (i+4 != len(poly) or j != 24):
                co = surface.project(co)
            points.append(tuple(co))
    line.update(points=points, bezier=[tuple(v) for v in poly], fit_signature=signature(points))


def fit_line(line, surface):
    if 'verts' not in line:
        evaluate(line, fit(line['points']), surface)


def move(line, original, handle, parameter, delta, surface):
    poly = polygon(original)
    if parameter is None:
        knot, tangent = handle
        indices = [3*knot+tangent] if tangent else range(max(0,3*knot-1), min(len(poly),3*knot+2))
        for i in indices:
            poly[i] += delta
        if not tangent:
            i = 3*knot
            poly[i] = surface.symmetry.constrain(surface.project(poly[i]), original=poly[i]-delta)
    else:
        spans = (len(poly)-1)//3
        u = min(spans-1e-6, max(1e-6, parameter*spans))
        i = int(u)
        t = u-i
        # Distribute the displacement between the two tangent controls. The
        # grabbed point follows the cursor while both adjoining knots stay put.
        b, c = 3*t*(1-t)**2, 3*t*t*(1-t)
        denom = max(b*b+c*c, 1e-6)
        poly[3*i+1] += delta*(b/denom)
        poly[3*i+2] += delta*(c/denom)
    evaluate(line, poly, surface)


def insert_knot(line, parameter, surface):
    """de Casteljau subdivision preserves the two halves of the original cubic."""
    poly = polygon(line)
    spans = (len(poly)-1)//3
    u = min(spans, max(0., parameter*spans))
    if abs(u-round(u)) < 1e-4:
        return False
    i = int(u)
    t = u-i
    a,b,c,d = poly[3*i:3*i+4]
    ab,bc,cd = a.lerp(b,t),b.lerp(c,t),c.lerp(d,t)
    left,right = ab.lerp(bc,t),bc.lerp(cd,t)
    poly[3*i:3*i+4] = [a,ab,left,left.lerp(right,t),right,cd,d]
    evaluate(line,poly,surface)
    return True
