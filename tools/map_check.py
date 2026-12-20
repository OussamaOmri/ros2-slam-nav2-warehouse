#!/usr/bin/env python3
"""Map accuracy check: python3 tools/map_check.py src/amr_nav/maps/warehouse.yaml"""
# Compare shelf/pillar centres in the saved map with the world file (map frame = world shifted by +8 m in x).
import sys, yaml, numpy as np
from PIL import Image
from scipy import ndimage
meta = yaml.safe_load(open(sys.argv[1])); img = np.array(Image.open(sys.argv[1].replace('.yaml', '.pgm')))
res, (ox, oy, _) = meta['resolution'], meta['origin']
occ = img < 100
lab, n = ndimage.label(occ)
truth = {'shelf': [(-1+8, y) for y in (-3.9, -1.3, 1.3, 3.9)], 'pillar': [(7+8, 2.6), (-8+8, -2.6)]}
found = []
for i in range(1, n + 1):
    rr, cc = np.where(lab == i)
    if len(rr) < 15: continue
    w, h = (cc.max()-cc.min()+1)*res, (rr.max()-rr.min()+1)*res
    if w > 15 or h > 10: continue  # outer wall
    # bounding-box centre: the mean of the cells is pulled toward whichever end got more LiDAR hits
    found.append((ox + ((cc.min()+cc.max())/2+0.5)*res, oy + (img.shape[0]-(rr.min()+rr.max())/2-0.5)*res, w, h))
errs = []
for kind, pts in truth.items():
    for tx, ty in pts:
        fx, fy, w, h = min(found, key=lambda f: (f[0]-tx)**2 + (f[1]-ty)**2)
        e = np.hypot(fx-tx, fy-ty); errs.append(e)
        print(f'{kind} true=({tx:.2f},{ty:.2f}) map=({fx:.2f},{fy:.2f}) size={w:.2f}x{h:.2f} m err={e*100:.1f} cm')
print(f'objects found={len(found)}  mean err={np.mean(errs)*100:.1f} cm  max err={np.max(errs)*100:.1f} cm')

# Surface check: how far each occupied map cell lies outside the true walls/shelves/pillars (0 if inside one).
# Unlike centres, this does not depend on which faces the LiDAR happened to see.
from scipy.optimize import minimize
# (centre x, centre y, size x, size y) from worlds/warehouse.sdf, already shifted into the map frame (+8 m in x)
boxes = np.array([(0+8, 7.1, 20.4, 0.2), (0+8, -7.1, 20.4, 0.2), (10.1+8, 0, 0.2, 14), (-10.1+8, 0, 0.2, 14)]
                 + [(-1+8, y, 10, 0.6) for y in (-3.9, -1.3, 1.3, 3.9)]
                 + [(7+8, 2.6, 0.4, 0.4), (-8+8, -2.6, 0.4, 0.4)])
rr, cc = np.where(occ)
pts = np.c_[ox + (cc + 0.5) * res, oy + (img.shape[0] - rr - 0.5) * res]

def surface_dist(p):
    """Distance of each point to the nearest box; 0 for points inside a box (occupied there is correct)."""
    d = np.abs(p[:, None, :] - boxes[None, :, :2]) - boxes[None, :, 2:] / 2  # per-axis gap, (N, boxes, 2)
    return np.hypot(*np.clip(d, 0, None).transpose(2, 0, 1)).min(axis=1)

def moved(p, x):
    c, s = np.cos(x[2]), np.sin(x[2])
    return p @ np.array([[c, s], [-s, c]]) + x[:2]

def report(name, d):
    print(f'{name}: cells={len(d)} mean={d.mean()*100:.1f} cm  median={np.median(d)*100:.1f} cm  '
          f'95%={np.percentile(d, 95)*100:.1f} cm  max={d.max()*100:.1f} cm')

raw = surface_dist(pts)
report('surface error, map as saved', raw)
# Best rigid fit shows how much of the error is one global shift/rotation of the whole map vs local shape.
fit = minimize(lambda x: surface_dist(moved(pts, x)).mean(), [0, 0, 0], method='Nelder-Mead',
               options={'initial_simplex': [[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, np.radians(1)]]})
report(f'surface error after best rigid fit (dx={fit.x[0]*100:.1f} cm, dy={fit.x[1]*100:.1f} cm, '
       f'rot={np.degrees(fit.x[2]):.2f} deg)', surface_dist(moved(pts, fit.x)))
# self-check: on the north wall face -> 0, inside a shelf -> 0, 0.1 m into the aisle beside shelf 4 -> 0.1
assert np.allclose(surface_dist(np.array([[8.0, 7.0], [7.0, 3.9], [7.0, 3.5]])), [0, 0, 0.1])
within = [(raw <= t).mean() * 100 for t in (res / 2, res, 2 * res)]
print(f'cells within half a cell / 1 cell / 2 cells of a true surface: {within[0]:.0f}% / {within[1]:.0f}% / {within[2]:.0f}%')
