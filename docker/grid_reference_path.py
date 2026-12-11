#!/usr/bin/env python3
"""Reference ("A*-like" ground truth) shortest collision-free 3D path on the full prior map.

The paper scores path quality against an A* search on the known map (Table III). This does the
same kind of thing: voxelize map.ply, inflate obstacles by the robot radius, and run a 26-connected
minimum-cost search (scikit-image MCP_Geometric = Dijkstra with Euclidean step costs) between
start and goal. Prints the grid path length (which slightly over-estimates the true Euclidean
shortest path because of the 26-connectivity).

Usage: grid_reference_path.py map.ply -- sx,sy,sz gx,gy,gz [gx2,gy2,gz2 ...] [--res 0.5] [--inflate 0.8] [--zmax 30]
Needs numpy, scipy, scikit-image (not installed in the demo image; run with any python env).
"""
import argparse
import time
import numpy as np
from scipy import ndimage
from skimage.graph import MCP_Geometric

PLY_TYPES = {'float': '<f4', 'double': '<f8', 'uchar': 'u1', 'int': '<i4', 'uint': '<u4'}


def load_ply(path):
    with open(path, 'rb') as f:
        props, n = [], 0
        while True:
            line = f.readline().decode('ascii', 'ignore').strip()
            if line.startswith('element vertex'):
                n = int(line.split()[-1])
            elif line.startswith('property') and 'list' not in line:
                _, t, name = line.split()
                props.append((name, PLY_TYPES[t]))
            elif line == 'end_header':
                break
        d = np.frombuffer(f.read(np.dtype(props).itemsize * n), dtype=np.dtype(props), count=n)
    return np.stack([d['x'], d['y'], d['z']], 1).astype(np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('map')
    ap.add_argument('start')
    ap.add_argument('goals', nargs='+')
    ap.add_argument('--res', type=float, default=0.5)
    ap.add_argument('--inflate', type=float, default=0.8)
    ap.add_argument('--zmin', type=float, default=0.5)
    ap.add_argument('--zmax', type=float, default=30.0)
    a = ap.parse_args()
    p = load_ply(a.map)
    lo = p.min(0) - 2.0
    lo[2] = 0.0
    hi = p.max(0) + 2.0
    hi[2] = a.zmax
    shape = np.ceil((hi - lo) / a.res).astype(int)
    occ = np.zeros(shape, bool)
    q = p[(p[:, 2] >= 0.0) & (p[:, 2] < a.zmax)]
    # ground below zmin is treated as an obstacle layer too (cells below zmin are blocked)
    idx = np.floor((q - lo) / a.res).astype(int)
    occ[idx[:, 0], idx[:, 1], idx[:, 2]] = True
    r = int(np.ceil(a.inflate / a.res))
    zz, yy, xx = np.mgrid[-r:r + 1, -r:r + 1, -r:r + 1]
    ball = (xx ** 2 + yy ** 2 + zz ** 2) <= r * r
    t = time.time()
    occ = ndimage.binary_dilation(occ, structure=ball)
    occ[:, :, :int(np.ceil(a.zmin / a.res))] = True
    cost = np.where(occ, np.inf, 1.0)
    print('grid %s res %.2f m, inflate %.2f m, dilation %.1fs' % (tuple(shape.tolist()), a.res, a.inflate, time.time() - t))
    pts = [np.array([float(v) for v in a.start.split(',')])] + [np.array([float(v) for v in g.split(',')]) for g in a.goals]
    total = 0.0
    for s, g in zip(pts[:-1], pts[1:]):
        si = tuple(np.floor((s - lo) / a.res).astype(int))
        gi = tuple(np.floor((g - lo) / a.res).astype(int))
        for c in (si, gi):
            if occ[c]:
                cost[c] = 1.0  # allow endpoints even if inside inflation
        t = time.time()
        m = MCP_Geometric(cost, fully_connected=True)
        m.find_costs([si], [gi])
        path = np.array(m.traceback(gi), float) * a.res + lo
        L = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
        total += L
        print('REF %s -> %s: grid shortest path %.1f m (straight %.1f m), %d cells, %.1fs'
              % (tuple(s.tolist()), tuple(g.tolist()), L, np.linalg.norm(g - s), len(path), time.time() - t))
    print('REF total %.1f m' % total)


if __name__ == '__main__':
    main()
