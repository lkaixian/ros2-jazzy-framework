import math

import pytest

from nav_extension import nav_logic as nl


def test_yaw_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.7, 2.9):
        x, y, z, w = nl.yaw_to_quat(yaw)
        assert nl.quat_to_yaw(x, y, z, w) == pytest.approx(yaw)
        assert x * x + y * y + z * z + w * w == pytest.approx(1.0)


def test_bearing_and_distance():
    assert nl.bearing((0, 0), (1, 1)) == pytest.approx(math.pi / 4)
    assert nl.bearing((1, 1), (0, 1)) == pytest.approx(math.pi)
    assert nl.distance((0, 0), (3, 4)) == 5.0


def test_goal_yaw_cases():
    assert nl.goal_yaw((0, 0, 1.0), (5, 0), yaw=0.3) == 0.3                 # explicit wins
    assert nl.goal_yaw((0, 0, 1.0), (0, 5)) == pytest.approx(math.pi / 2)  # direction of travel
    assert nl.goal_yaw((2, 2, 1.25), (2.01, 2.0)) == 1.25                 # already there: keep
    assert nl.goal_yaw(None, (3, 3)) == 0.0                                 # TF unknown


def write(tmp_path, text):
    p = tmp_path / 'places.yaml'
    p.write_text(text)
    return str(p)


def test_load_places(tmp_path):
    places = nl.load_places(write(tmp_path, 'places:\n  a: {x: 1, y: 2, yaw: 0.5}\n  b-2: {x: 0, y: 0}\n'))
    assert places == {'a': (1.0, 2.0, 0.5), 'b-2': (0.0, 0.0, 0.0)}
    assert nl.places_listing(places) == 'a, b-2'
    assert nl.places_listing({}) == '(none configured)'


@pytest.mark.parametrize('text', [
    'nothing: 1\n',                                            # no places key
    'places: [1, 2]\n',                                        # wrong type
    'places:\n  bad name: {x: 1, y: 2}\n',                     # space in name
    'places:\n  ../x: {x: 1, y: 2}\n',                         # traversal-looking name
    'places:\n  a: {x: one, y: 2}\n',                          # non numeric
    'places:\n  a: {y: 2}\n',                                  # missing x
    'places:\n  a: {x: .nan, y: 2}\n',                         # not finite
    'places: {a: {x: 1, y: 2}\n',                              # broken yaml
])
def test_load_places_rejects_bad_files(tmp_path, text):
    with pytest.raises(nl.PlacesError):
        nl.load_places(write(tmp_path, text))


def test_missing_places_file_is_an_error_not_a_crash(tmp_path):
    with pytest.raises(nl.PlacesError):
        nl.load_places(str(tmp_path / 'nope.yaml'))


def test_map_path_stays_inside_map_dir(tmp_path):
    assert nl.map_base_path(str(tmp_path), 'room1') == str(tmp_path / 'room1')
    for bad in ('../escape', '/etc/passwd', 'a/b', '', 'x' * 61, 'a b', 'a.yaml'):
        with pytest.raises(ValueError):
            nl.map_base_path(str(tmp_path), bad)


def test_nav_result_mapping():
    assert nl.nav_result(4) == (True, 'arrived')
    assert nl.nav_result(5) == (False, 'cancelled')
    ok, msg = nl.nav_result(6, 105, 'Failed to find a valid path')
    assert not ok and 'aborted' in msg and 'valid path' in msg
    assert nl.nav_result(6, 7, '')[1].endswith('error code 7')
    assert not nl.nav_result(2)[0]                             # unexpected status is a failure


def test_region_is_a_polygon_place(tmp_path):
    f = write(tmp_path, 'places:\n  a: {x: 1, y: 2}\n  room: {polygon: [[0, 0], [4, 0], [4, 3], [0, 3]]}\n  lshape: {polygon: [[0, 0], [4, 0], [4, 1], [1, 1], [1, 4], [0, 4]], yaw: 1.0}\n')
    places, regions = nl.load_places(f), nl.load_regions(f)
    assert set(regions) == {'room', 'lshape'} and places['a'] == (1.0, 2.0, 0.0)
    x, y, yaw = places['room']
    assert nl.in_polygon((x, y), regions['room']) and yaw is None      # the deepest inside point, heading of travel
    assert places['lshape'][2] == 1.0
    cands = nl.region_candidates(regions['lshape'])
    assert len(cands) >= 2 and all(nl.in_polygon(c, regions['lshape']) for c in cands)     # the empty corner of the L is never a goal
    assert all(nl.distance(a, b) >= 0.6 for a in cands for b in cands if a != b)


@pytest.mark.parametrize('poly', ['[[0, 0], [1, 1]]', '[[0, 0], [1, 1], [2, 2]]', '[[0, 0], [a, 1], [2, 2]]'])
def test_bad_polygons_are_refused(tmp_path, poly):
    with pytest.raises(nl.PlacesError):
        nl.load_places(write(tmp_path, f'places:\n  r: {{polygon: {poly}}}\n'))


def test_approach_stops_short_of_the_nearest_return_in_the_bearing():
    import math
    inc = math.radians(1.0)
    rng = [float('inf')] * 360
    k = int(round((math.radians(30) - (-math.pi)) / inc))       # a chair leg 30 degrees to the left at 2.0 m
    rng[k] = 2.0
    d = nl.sector_range(-math.pi, inc, rng, math.radians(30), 0.17)
    assert d == 2.0
    assert nl.sector_range(-math.pi, inc, rng, math.radians(-60), 0.17) is None      # nothing that way
    x, y, yaw = nl.approach_goal((1.0, 2.0, 0.0), math.radians(30), 2.0, 0.9)
    assert abs(math.hypot(x - 1.0, y - 2.0) - 1.1) < 1e-9 and abs(yaw - math.radians(30)) < 1e-9
    assert nl.approach_goal((0, 0, 0), 0.0, 1.0, 0.9) is None                           # already there


def test_a_rear_facing_lidar_is_turned_by_its_yaw_offset():
    import math
    inc = math.radians(1.0)
    rng = [float('inf')] * 360
    rng[180] = 2.0                                   # lidar bearing 0 deg (index 180 from -pi) = straight BEHIND on this robot
    assert nl.sector_range(-math.pi, inc, rng, math.pi, 0.17, yaw_offset=math.pi) == 2.0     # base bearing 180 deg
    assert nl.sector_range(-math.pi, inc, rng, 0.0, 0.17, yaw_offset=math.pi) is None        # nothing ahead


def test_frontier_goals_find_the_open_edge_nearest_first_and_skip_tried_ones():
    w = h = 40                                  # 0.1 m cells: a 4 m room, walls round it, the east side (x >= 30) still unknown, a 1 cell gap would be too small
    g = [-1] * (w * h)
    for y in range(5, 35):
        for x in range(5, 30):
            g[y * w + x] = 0
    for x in range(4, 30):
        g[4 * w + x] = g[35 * w + x] = 100
    for y in range(4, 36):
        g[y * w + 4] = 100
    goals = nl.frontier_goals(g, w, h, 0.1, 0.0, 0.0, (1.0, 2.0))
    assert goals and all(2.5 <= x <= 3.1 for x, _ in goals)               # on the open east edge
    assert nl.frontier_goals(g, w, h, 0.1, 0.0, 0.0, (1.0, 2.0), visited=goals) == []
    assert nl.frontier_goals([0] * (w * h), w, h, 0.1, 0.0, 0.0, (1.0, 2.0)) == []      # fully known: nothing to explore
