from bt_common.person_guard import person_ahead

W = 640


def test_only_a_near_person_overlapping_the_centre_band_counts():
    assert person_ahead([(250, 400, 0.9)], W)                 # in front, 0.9 m
    assert not person_ahead([(250, 400, 1.5)], W)             # too far
    assert not person_ahead([(0, 100, 0.5)], W)               # near but far to the side (path is 128..512)
    assert person_ahead([(450, 600, 0.5)], W)                 # box edge reaches into the path
    assert not person_ahead([(250, 400, 0.0)], W)             # distance unknown: ignored
    assert not person_ahead([], W)
