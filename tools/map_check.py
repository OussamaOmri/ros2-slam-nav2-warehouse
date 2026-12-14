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
    found.append((ox + (cc.mean()+0.5)*res, oy + (img.shape[0]-rr.mean()-0.5)*res, w, h))
errs = []
for kind, pts in truth.items():
    for tx, ty in pts:
        fx, fy, w, h = min(found, key=lambda f: (f[0]-tx)**2 + (f[1]-ty)**2)
        e = np.hypot(fx-tx, fy-ty); errs.append(e)
        print(f'{kind} true=({tx:.2f},{ty:.2f}) map=({fx:.2f},{fy:.2f}) size={w:.2f}x{h:.2f} m err={e*100:.1f} cm')
print(f'objects found={len(found)}  mean err={np.mean(errs)*100:.1f} cm  max err={np.max(errs)*100:.1f} cm')
