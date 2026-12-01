import math

import pytest

from swarm_backend.swarm.arc import arc_points, slot_angles, sectors


def test_three_slots_sit_in_the_middle_of_their_slices():
    assert slot_angles(3) == pytest.approx([-30, 0, 30])


def test_one_slot_is_straight_ahead():
    assert slot_angles(1) == [0.0]
    with pytest.raises(ValueError):
        slot_angles(0)


def test_arc_points_are_on_the_circle_and_the_middle_one_faces_the_threat():
    center = (5.0, -2.0, -20.0)
    points = arc_points(center, math.pi / 2, 80.0, 3)  # threat to the east
    assert all(math.dist(p, center) == pytest.approx(80.0) for p in points)
    assert all(p[2] == center[2] for p in points)
    assert points[1] == pytest.approx((5.0, 78.0, -20.0))
    assert points[0][0] > points[1][0] > points[2][0]  # -30 deg is to the left of east: north


def test_sectors_split_the_arc_evenly():
    assert sectors([0, 1, 2]) == {0: (-45, -15), 1: (-15, 15), 2: (15, 45)}


def test_losing_the_middle_drone_widens_the_two_others_to_45_degrees():
    assert sectors([0, 2]) == {0: (-45, 0), 2: (0, 45)}


def test_no_drones_no_sectors():
    assert sectors([]) == {}


def test_aim_bearing_points_at_the_sector_direction_from_the_base():
    from swarm_backend.swarm.arc import aim_bearing_deg
    base = (0.0, 0.0)
    # A drone at the middle slot (due north) aiming straight ahead sees due north.
    assert aim_bearing_deg((60.0, 0.0, -20.0), base, 0.0, 0.0, 90.0) == pytest.approx(0.0)
    # Aiming at +15 degrees from the base, from the side, is not a 15 degree turn.
    bearing = aim_bearing_deg((60.0, 0.0, -20.0), base, 0.0, 15.0, 90.0)
    assert bearing == pytest.approx(40.86, abs=0.01)


# --- the full circle (scenarios/scaled.yaml) -------------------------------------------

def test_on_the_full_circle_all_twelve_tile_the_circle_round_their_own_slots():
    split = sectors(range(12), 360.0, 12)
    for k, angle in enumerate(slot_angles(12, 360.0)):
        assert split[k] == pytest.approx((angle - 15, angle + 15))


def test_on_the_full_circle_only_the_neighbours_of_a_gap_widen():
    # Slots 10 and 11 (+135, +165) are off attacking: 9 (+105) and 0 (-165) share their
    # 60 degrees; everybody else keeps exactly their 30.
    split = sectors(range(10), 360.0, 12)
    angles = slot_angles(12, 360.0)
    assert split[9] == pytest.approx((90.0, 150.0))
    assert split[0] == pytest.approx((-210.0, -150.0))  # = 150 .. 210 round the back
    for k in range(1, 9):
        assert split[k] == pytest.approx((angles[k] - 15, angles[k] + 15))


def test_on_the_full_circle_the_sectors_still_cover_every_direction_once():
    active = [0, 2, 3, 7, 11]
    split = sectors(active, 360.0, 12)
    assert sum(hi - lo for lo, hi in split.values()) == pytest.approx(360.0)
    for direction in range(-180, 180, 7):
        owners = [s for s, (lo, hi) in split.items()
                  if any(lo <= direction + turn < hi for turn in (-360, 0, 360))]
        assert len(owners) == 1, (direction, owners)
    for slot in active:  # each drone's own direction stays in its sector
        lo, hi = split[slot]
        assert lo < slot_angles(12, 360.0)[slot] < hi


def test_one_drone_left_on_the_circle_watches_all_of_it():
    assert sectors([4], 360.0, 12) == {4: pytest.approx((-225.0, 135.0))}  # slot 4: -45 deg


def test_the_full_circle_needs_the_number_of_slots():
    with pytest.raises(ValueError):
        sectors([0, 1], 360.0)
    with pytest.raises(ValueError):
        sectors([0, 12], 360.0, 12)


def test_drones_face_the_threat_on_an_arc_and_straight_out_on_the_circle():
    from swarm_backend.swarm.arc import facing_deg
    assert facing_deg(10.0, -30.0, 90.0) == 10.0
    assert facing_deg(10.0, -165.0, 360.0) == -155.0
    assert facing_deg(10.0, -30.0, 90.0, outward=True) == -20.0  # surveillance.face_outward
