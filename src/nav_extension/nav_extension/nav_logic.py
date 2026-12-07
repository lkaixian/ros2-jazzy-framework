"""Pure logic for the navigation BT nodes (no ROS imports): places, geometry, map names, results."""
import math
import os
import re

import yaml

NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,60}$')
GOAL_STATUS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}   # action_msgs/GoalStatus


class PlacesError(ValueError):
    pass


def valid_name(name):
    return bool(NAME_RE.match(name))


def yaw_to_quat(yaw):
    """Planar rotation -> (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def bearing(frm, to):
    """Heading (rad) of the straight line frm -> to, both (x, y)."""
    return math.atan2(to[1] - frm[1], to[0] - frm[0])


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def goal_yaw(current, target, yaw=None, min_travel=0.05):
    """Final heading for a goal. Given -> as is. Omitted -> the direction of travel from the
    current pose (the robot ends facing where it was heading); keeps the current heading if the
    goal is practically where the robot already is; 0 if the pose is unknown.

    current: (x, y, yaw) or None; target: (x, y).
    """
    if yaw is not None:
        return yaw
    if current is None:
        return 0.0
    if distance(current, target) < min_travel:
        return current[2]
    return bearing(current, target)


def sector_range(angle_min, angle_inc, ranges, centre, half, rmin=0.25, rmax=12.0, yaw_offset=0.0):
    """Nearest valid scan return within `half` rad of the bearing `centre` (base frame, left positive), or None. yaw_offset = the lidar's yaw on the base
    (this robot's lidar faces the rear: pi, = base_to_laser in navigation.yaml)."""
    best = None
    for i, r in enumerate(ranges):
        if not (rmin <= r <= rmax):         # also drops inf / nan
            continue
        a = math.atan2(math.sin(angle_min + i * angle_inc + yaw_offset - centre), math.cos(angle_min + i * angle_inc + yaw_offset - centre))
        if abs(a) <= half and (best is None or r < best):
            best = r
    return best


def approach_goal(pose, bearing, dist, stop, min_travel=0.15):
    """(x, y, yaw) to stand `stop` m short of something `dist` m away along `bearing` (rad left of the robot's heading), facing it; None when already that close."""
    travel = dist - stop
    if travel < min_travel:
        return None
    yaw = pose[2] + bearing
    return pose[0] + travel * math.cos(yaw), pose[1] + travel * math.sin(yaw), yaw


def _parse_polygon(name, raw):
    try:
        poly = [(float(x), float(y)) for x, y in raw]
    except (TypeError, ValueError):
        raise PlacesError(f"place {name!r}: polygon must be a list of [x, y] numbers") from None
    if len(poly) < 3 or not all(math.isfinite(v) for pt in poly for v in pt):
        raise PlacesError(f'place {name!r}: a polygon needs at least 3 finite corners')
    if abs(_area(poly)) < 0.01:
        raise PlacesError(f'place {name!r}: the polygon has no area (corners in a line?)')
    return poly


def _area(poly):
    return sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(poly, poly[1:] + poly[:1])) / 2.0


def in_polygon(pt, poly):
    x, y = pt
    inside = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def _edge_clearance(pt, poly):
    best = math.inf
    for a, b in zip(poly, poly[1:] + poly[:1]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (dx * dx + dy * dy or 1.0)))
        best = min(best, math.hypot(pt[0] - a[0] - t * dx, pt[1] - a[1] - t * dy))
    return best


def region_candidates(poly, n=4, step=0.25, apart=0.6):
    """Up to n goal points inside the polygon, the ones furthest from its edges first (walls and furniture sit at the edges), at least `apart` m from each other:
    the first is tried, and the next when Nav2 cannot reach it."""
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    pts = []
    x = min(xs)
    while x <= max(xs):
        y = min(ys)
        while y <= max(ys):
            if in_polygon((x, y), poly):
                pts.append(((x, y), _edge_clearance((x, y), poly)))
            y += step
        x += step
    out = []
    for pt, _ in sorted(pts, key=lambda c: -c[1]):
        if all(distance(pt, o) >= apart for o in out):
            out.append(pt)
        if len(out) == n:
            break
    return out or [(sum(xs) / len(xs), sum(ys) / len(ys))]     # a sliver thinner than the grid: its middle


def load_regions(path):
    """{name: [(x, y), ...]} for the places given as `polygon: [[x, y], ...]` (a region the robot may go to anywhere inside)."""
    try:
        with open(path) as f:
            raw = (yaml.safe_load(f) or {}).get('places')
    except (OSError, yaml.YAMLError) as e:
        raise PlacesError(f'cannot read places file {path}: {e}') from None
    return {n: _parse_polygon(n, p['polygon']) for n, p in (raw or {}).items() if isinstance(p, dict) and 'polygon' in p}


def load_places(path):
    """{name: (x, y, yaw)} from a places YAML; raises PlacesError with a readable message. A region (`polygon:`) is listed with its best inside point and yaw None
    (unless it has a yaw): the heading of travel."""
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError) as e:
        raise PlacesError(f'cannot read places file {path}: {e}') from None
    raw = data.get('places')
    if not isinstance(raw, dict):
        raise PlacesError(f"{path}: expected a top-level 'places:' mapping")
    out = {}
    for name, p in raw.items():
        if not isinstance(name, str) or not valid_name(name):
            raise PlacesError(f'place name {name!r}: use 1-60 of A-Z a-z 0-9 _ -')
        if isinstance(p, dict) and 'polygon' in p:
            x, y = region_candidates(_parse_polygon(name, p['polygon']))[0]
            out[name] = (x, y, float(p['yaw']) if 'yaw' in p else None)
            continue
        try:
            x, y, yaw = float(p['x']), float(p['y']), float(p.get('yaw', 0.0))
        except (KeyError, TypeError, ValueError):
            raise PlacesError(f"place {name!r}: needs numeric x and y (yaw optional)") from None
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise PlacesError(f'place {name!r}: coordinates must be finite')
        out[name] = (x, y, yaw)
    return out


def places_listing(places):
    return ', '.join(sorted(places)) if places else '(none configured)'


def map_base_path(map_dir, file):
    """<map_dir>/<file> for the map saver (no extension); `file` must be a plain name so a plan
    cannot write outside map_dir."""
    if not valid_name(file):
        raise ValueError(f'invalid map file name {file!r}: use 1-60 of A-Z a-z 0-9 _ -')
    return os.path.join(os.path.expanduser(map_dir), file)


def nav_result(status, error_code=0, error_msg=''):
    """(ok, message) for a finished NavigateToPose goal."""
    name = GOAL_STATUS.get(status, f'status {status}')
    if status == 4:
        return True, 'arrived'
    if status == 5:
        return False, 'cancelled'
    detail = error_msg or (f'error code {error_code}' if error_code else 'no reason given')
    return False, f'navigation {name.lower()}: {detail}'


def frontier_goals(data, w, h, res, ox, oy, robot, visited=(), min_cells=6, min_dist=1.0, clear_m=0.35, apart=1.0):
    """Where to drive to see more of a map that is still being built: the free cells that touch unknown space (frontiers), grouped, nearest group first.
    data = OccupancyGrid values row by row (-1 unknown, 0 free, >=65 wall); robot = (x, y) in the map frame. A group needs `min_cells` cells (a gap in a wall is not a
    doorway), its goal point is the group's cell closest to its middle, with no wall within `clear_m`; goals closer than `min_dist` to the robot or `apart` to a
    place in `visited` are skipped. Returns [(x, y), ...] by distance from the robot. shortcut: grid walk in pure Python (fine to about 600 x 600 cells)."""
    def at(cx, cy):
        return data[cy * w + cx] if 0 <= cx < w and 0 <= cy < h else 100      # off the map counts as wall, not as unexplored
    front = {(cx, cy) for cy in range(h) for cx in range(w) if data[cy * w + cx] == 0
             and any(at(cx + dx, cy + dy) == -1 for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)))}
    r = max(1, int(clear_m / res))
    out, seen = [], set()
    for start in sorted(front):
        if start in seen:
            continue
        group, todo = [], [start]
        seen.add(start)
        while todo:
            c = todo.pop()
            group.append(c)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (c[0] + dx, c[1] + dy)
                    if n in front and n not in seen:
                        seen.add(n)
                        todo.append(n)
        if len(group) < min_cells:
            continue
        mx, my = sum(c[0] for c in group) / len(group), sum(c[1] for c in group) / len(group)
        for c in sorted(group, key=lambda c: (c[0] - mx) ** 2 + (c[1] - my) ** 2):
            if all(at(c[0] + dx, c[1] + dy) < 65 for dx in range(-r, r + 1) for dy in range(-r, r + 1)):
                p = (ox + (c[0] + 0.5) * res, oy + (c[1] + 0.5) * res)
                if distance(p, robot) >= min_dist and all(distance(p, v) >= apart for v in visited):
                    out.append(p)
                break
    return sorted(out, key=lambda p: distance(p, robot))
