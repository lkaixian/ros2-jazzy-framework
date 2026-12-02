#!/usr/bin/env python3
"""Is the map finished? Lists the unexplored openings and noise so you know where to drive next.

  python3 tools/map_check.py ~/maps/arena1          # a saved map (.yaml/.pgm)
  python3 tools/map_check.py --live                 # the map slam_toolbox is building now (/map); run it while you drive, again at the end
Prints: size and explored area, OPENINGS (free cells next to unknown space: a gap in a wall, a door never looked through, an unfinished corner) as
x, y in map metres with their extent, and isolated speckles (people or reflections left as dots). Openings at the map's outer edge that lead to
unknown space are normal for a door; openings INSIDE the arena are where to go back and look. shortcut: 4-neighbour frontiers on the saved grid, no
loop-closure check: also look at the map in rviz for doubled walls (a drifted loop).
"""
import argparse
import os
import sys

import numpy as np

FREE, OCC, UNK = 0, 100, -1


def load_pgm(path):
    """Saved map -> (grid with FREE/OCC/UNK, bottom row first, resolution, origin_x, origin_y)."""
    import cv2
    import yaml
    meta = yaml.safe_load(open(path if path.endswith('.yaml') else path + '.yaml'))
    img = cv2.imread(os.path.join(os.path.dirname(os.path.abspath(path if path.endswith('.yaml') else path + '.yaml')), meta['image']), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise SystemExit(f'cannot read the map image {meta["image"]}')
    occ = (255 - img) / 255.0 if not meta.get('negate') else img / 255.0
    g = np.full(img.shape, UNK, dtype=np.int8)
    g[occ > meta.get('occupied_thresh', 0.65)] = OCC
    g[occ < meta.get('free_thresh', 0.25)] = FREE
    return g[::-1], float(meta['resolution']), float(meta['origin'][0]), float(meta['origin'][1])


def analyse(g, res, ox, oy, min_cells=8):
    """-> dict(area_m2, openings=[(x, y, width_m)], speckles, size). openings are the connected groups of free cells with an unknown 4-neighbour."""
    import cv2
    label = lambda m: cv2.connectedComponents(m.astype(np.uint8), connectivity=8)      # noqa: E731  -> (count incl. background, labels)
    free, unk, occ = g == FREE, g == UNK, g == OCC
    pad = np.pad(unk, 1, constant_values=False)
    near_unknown = pad[:-2, 1:-1] | pad[2:, 1:-1] | pad[1:-1, :-2] | pad[1:-1, 2:]
    n, lab = label(free & near_unknown)
    openings = []
    for i in range(1, n):
        ys, xs = np.nonzero(lab == i)
        if len(ys) >= min_cells:
            k = int(np.argmin((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2))      # the member cell nearest the middle: a point that really is on the opening
            openings.append((round(ox + (xs[k] + 0.5) * res, 2), round(oy + (ys[k] + 0.5) * res, 2), round(max(np.ptp(xs), np.ptp(ys)) * res, 2)))
    openings.sort(key=lambda o: -o[2])
    on, olab = label(occ)
    sizes = np.bincount(olab.ravel())[1:]
    return {'area_m2': round(float((free | occ).sum()) * res * res, 1), 'openings': openings,
            'speckles': int(sum(1 for s in sizes if s <= 2)), 'size': g.shape}


def report(r):
    print(f"explored {r['area_m2']} m2 (grid {r['size'][1]}x{r['size'][0]})")
    if r['openings']:
        print(f"{len(r['openings'])} OPENINGS into unknown space (x, y in the map frame, width): the biggest first")
        for x, y, w in r['openings'][:12]:
            print(f'   x={x:+.2f}  y={y:+.2f}   {w:.2f} m wide')
        print('Doors and the arena entrance are expected. Anything inside the arena: drive there, look through it, check again.')
    else:
        print('no openings: the explored area is closed')
    print(f"speckles (isolated occupied dots, people / reflections): {r['speckles']}" + ('   many: a person walked through, consider re-mapping that part' if r['speckles'] > 40 else ''))


def live():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    rclpy.init()
    node = rclpy.create_node('map_check')
    got = []
    node.create_subscription(OccupancyGrid, '/map', got.append, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    for _ in range(100):
        rclpy.spin_once(node, timeout_sec=0.1)
        if got:
            break
    if not got:
        raise SystemExit('no /map: is slam_toolbox running (tools/map_session.sh)?')
    m = got[0]
    g = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
    g = np.where(g < 0, UNK, np.where(g >= 65, OCC, FREE)).astype(np.int8)
    return g, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map', nargs='?', help='saved map (.yaml or its base name), or --live')
    ap.add_argument('--live', action='store_true')
    a = ap.parse_args()
    if not a.live and not a.map:
        ap.error('give a map file or --live')
    report(analyse(*(live() if a.live else load_pgm(os.path.expanduser(a.map)))))


if __name__ == '__main__':
    sys.exit(main())
