#!/usr/bin/env python3
"""Record every /map update and write an animated GIF on Ctrl+C (or SIGTERM).

Usage: python3 tools/record_map_gif.py out.gif  (with use_sim_time not needed)
"""
import signal
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


def grid_to_image(m):
    a = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
    img = np.full(a.shape, 205, np.uint8)      # unknown = grey
    img[a == 0] = 254                           # free = white
    img[a > 50] = 0                             # occupied = black
    return Image.fromarray(np.flipud(img))     # map origin is bottom-left


class Rec(Node):
    def __init__(self):
        super().__init__('record_map_gif')
        self.frames = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, 'map', lambda m: self.frames.append((grid_to_image(m), m.info)), qos)


def main():
    out = sys.argv[1]
    rclpy.init()
    node = Rec()
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    frames = node.frames
    if not frames:
        print('no /map received')
        return 1
    # map grows: place every frame on the final canvas using its origin
    last = frames[-1][1]
    size = (last.width, last.height)
    padded = []
    for img, info in frames:
        col = round((info.origin.position.x - last.origin.position.x) / last.resolution)
        row = round((info.origin.position.y - last.origin.position.y) / last.resolution)
        canvas = Image.new('L', size, 205)
        canvas.paste(img, (col, size[1] - row - info.height))
        padded.append(canvas)
    padded[0].save(out, save_all=True, append_images=padded[1:], duration=300, loop=0)
    print(f'{len(padded)} frames -> {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
