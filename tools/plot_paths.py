#!/usr/bin/env python3
"""Draw trial paths (from run_trials.py *_paths.csv) on the saved map.

python3 tools/plot_paths.py MAP.yaml PATHS.csv OUT.png [--box X Y W H]... (repeatable) [--gif TRIAL OUT.gif]
--box draws an obstacle rectangle (map frame, metres); --gif animates one trial's path.
"""
import argparse
import csv

import yaml
from PIL import Image, ImageDraw

COLORS = [(31, 119, 180), (255, 127, 14), (44, 160, 44), (214, 39, 40), (148, 103, 189),
          (140, 86, 75), (227, 119, 194), (127, 127, 127), (188, 189, 34), (23, 190, 207)]


def main():
    ap = argparse.ArgumentParser()
    for name in ('map', 'paths', 'out'):
        ap.add_argument(name)
    ap.add_argument('--box', nargs=4, type=float, action='append', default=[])
    ap.add_argument('--gif', nargs=2)
    a = ap.parse_args()
    meta = yaml.safe_load(open(a.map))
    base = Image.open(a.map.rsplit('/', 1)[0] + '/' + meta['image']).convert('RGB')
    res, (ox, oy, _) = meta['resolution'], meta['origin']
    h = base.size[1]
    px = lambda x, y: ((x - ox) / res, h - (y - oy) / res)  # noqa: E731
    scale = 3
    base = base.resize((base.size[0] * scale, h * scale), Image.NEAREST)
    pxs = lambda x, y: tuple(v * scale for v in px(x, y))  # noqa: E731

    for x, y, w, hh in a.box:
        d = ImageDraw.Draw(base)
        d.rectangle([pxs(x - w / 2, y + hh / 2), pxs(x + w / 2, y - hh / 2)], fill=(200, 0, 0))

    paths = {}
    for r in csv.DictReader(open(a.paths)):
        paths.setdefault(int(r['trial']), []).append((float(r['x']), float(r['y'])))

    img = base.copy()
    d = ImageDraw.Draw(img)
    for t, pts in sorted(paths.items()):
        if len(pts) > 1:
            d.line([pxs(*p) for p in pts], fill=COLORS[(t - 1) % len(COLORS)], width=3)
    img.save(a.out)
    print(f'{len(paths)} trials drawn -> {a.out}')

    if a.gif:
        pts = paths[int(a.gif[0])]
        frames = []
        for k in range(2, len(pts) + 1):
            f = base.copy()
            ImageDraw.Draw(f).line([pxs(*p) for p in pts[:k]], fill=(31, 119, 180), width=4)
            x, y = pxs(*pts[k - 1])
            ImageDraw.Draw(f).ellipse([x - 6, y - 6, x + 6, y + 6], fill=(0, 0, 0))
            frames.append(f)
        frames[0].save(a.gif[1], save_all=True, append_images=frames[1:], duration=150, loop=0)
        print(f'{len(frames)} frames -> {a.gif[1]}')


if __name__ == '__main__':
    main()
