from swarm_backend.swarm.base_station import BaseConfig, BaseStation, Mode, Order, Sighting

NEAR, FAR = 400.0, 900.0  # inside / outside close_radius_m, both inside the leash


def station(**config):
    s = BaseStation([1, 2, 3], BaseConfig(**config))
    s.tick(0.0)
    return s


def see(drone, target='A', t=1.0, rng=FAR, confirmed=False):
    return Sighting(drone, target, t, rng, confirmed)


def engage_orders(orders):
    return [o for o in orders if o.mode is Mode.ENGAGE]


def mode(s, drone):
    return s.drones[drone].mode


def test_start_gives_every_drone_a_30_degree_sector():
    s = BaseStation([1, 2, 3])
    orders = s.tick(0.0)
    assert {o.drone_id: o.sector for o in orders} == {
        1: (-45, -15), 2: (-15, 15), 3: (15, 45)}
    assert not any(o.may_start for o in orders)
    assert s.tick(1.0) == []


def test_the_drone_that_sees_the_target_goes_and_the_others_widen_to_45():
    s = station()
    orders = s.on_sightings([see(2)], 1.0)
    assert engage_orders(orders) == [Order(2, Mode.ENGAGE, 'A')]
    patrol = {o.drone_id: o for o in orders if o.mode is Mode.PATROL}
    assert patrol[1].sector == (-45, 0) and patrol[3].sector == (0, 45)


def test_first_report_wins_and_ties_go_to_the_lowest_id():
    s = station()
    orders = s.on_sightings([see(3, t=1.0), see(1, t=1.2), see(2, t=1.0)], 1.5)
    assert [o.drone_id for o in engage_orders(orders)] == [2]
    assert mode(s, 1) is Mode.PATROL and mode(s, 3) is Mode.PATROL


def test_a_second_sighting_of_a_served_target_does_nothing():
    s = station()
    s.on_sightings([see(2)], 1.0)
    assert engage_orders(s.on_sightings([see(1, t=2.0)], 2.0)) == []


def test_the_last_patrol_drone_is_held_back_until_the_target_is_confirmed_and_close():
    s = station()
    s.on_sightings([see(1, 'A')], 1.0)
    s.on_sightings([see(2, 'B')], 2.0)  # two attackers, one left on patrol
    assert mode(s, 3) is Mode.PATROL
    assert not s.drones[3].target
    far = s.on_sightings([see(3, 'C', rng=FAR, confirmed=True)], 3.0)
    assert engage_orders(far) == []
    unconfirmed = s.on_sightings([see(3, 'D', rng=NEAR, confirmed=False)], 4.0)
    assert engage_orders(unconfirmed) == []
    close = s.on_sightings([see(3, 'C', rng=NEAR, confirmed=True)], 5.0)
    assert [o.drone_id for o in engage_orders(close)] == [3]


def test_the_held_back_drone_is_told_not_to_start_by_itself():
    s = station()
    s.on_sightings([see(1)], 1.0)
    orders = s.on_sightings([see(2, 'B')], 2.0)
    last = [o for o in orders if o.mode is Mode.PATROL]
    assert [(o.drone_id, o.may_start) for o in last] == [(3, False)]


def test_each_target_gets_one_drone_and_the_closest_is_served_first():
    s = station(reserve=2)  # only one drone may go
    s.on_sightings([see(1, 'far', rng=900), see(2, 'near', rng=300)], 1.0)
    assert s.drones[2].target == 'near'
    assert mode(s, 1) is Mode.PATROL


def test_a_target_beyond_the_leash_is_not_attacked():
    s = station()
    assert engage_orders(s.on_sightings([see(1, rng=1500)], 1.0)) == []


def test_waiting_target_is_served_when_it_comes_close():
    s = station(reserve=3)
    s.on_sightings([see(1, 'A', rng=FAR)], 1.0)
    assert mode(s, 1) is Mode.PATROL
    orders = s.on_sightings([see(1, 'A', t=5.0, rng=NEAR, confirmed=True)], 5.0)
    assert [o.drone_id for o in engage_orders(orders)] == [1]


def test_attacker_past_the_leash_turns_back_and_the_target_is_released():
    s = station()
    s.on_sightings([see(2)], 1.0)
    assert s.on_status(2, 900.0, 2.0) == []
    orders = s.on_status(2, 1100.0, 3.0)
    assert Order(2, Mode.RETURN) in orders
    assert mode(s, 2) is Mode.RETURN and 'A' not in s.targets


def test_attacker_that_loses_its_target_returns():
    s = station()
    s.on_sightings([see(2)], 1.0)
    orders = s.on_target_lost(2, 2.0)
    assert Order(2, Mode.RETURN) in orders
    assert mode(s, 2) is Mode.RETURN


def test_miss_with_a_surviving_attacker_sends_it_back():
    s = station()
    s.on_sightings([see(2)], 1.0)
    orders = s.on_miss(2, drone_alive=True, target_inbound=False, now=2.0)
    assert Order(2, Mode.RETURN) in orders
    assert 'A' not in s.targets


def test_miss_with_a_lost_attacker_sends_a_new_one_if_the_target_is_inbound():
    s = station()
    s.on_sightings([see(2, rng=FAR), see(1, rng=FAR, t=1.5)], 1.0)
    orders = s.on_miss(2, drone_alive=False, target_inbound=True, now=2.0)
    assert mode(s, 2) is Mode.LOST
    assert [o.drone_id for o in engage_orders(orders)] == [1]


def test_miss_with_a_lost_attacker_and_a_gone_target_sends_nobody():
    s = station()
    s.on_sightings([see(2)], 1.0)
    orders = s.on_miss(2, drone_alive=False, target_inbound=False, now=2.0)
    assert engage_orders(orders) == []
    assert mode(s, 2) is Mode.LOST
    patrol = {o.drone_id: o.sector for o in orders if o.mode is Mode.PATROL}
    assert patrol == {} or set(patrol) <= {1, 3}


def test_a_hit_removes_the_target_and_loses_the_attacker():
    s = station()
    s.on_sightings([see(2)], 1.0)
    s.on_hit(2, 2.0)
    assert mode(s, 2) is Mode.LOST and 'A' not in s.targets


def test_a_kill_removes_the_target_and_sends_the_attacker_back():
    s = station()
    s.on_sightings([see(2)], 1.0)
    orders = s.on_kill(2, 2.0)
    assert Order(2, Mode.RETURN) in orders
    assert mode(s, 2) is Mode.RETURN and 'A' not in s.targets
    s.on_returned(2, 3.0)
    assert mode(s, 2) is Mode.PATROL


def test_a_kill_by_a_drone_on_patrol_changes_nothing():
    s = station()
    assert s.on_kill(1, 2.0) == []
    assert mode(s, 1) is Mode.PATROL


def test_returned_drone_gets_its_sector_back_after_the_delay():
    s = station(resweep_delay_s=10.0)
    s.on_sightings([see(2)], 1.0)
    s.on_target_lost(2, 2.0)
    s.on_returned(2, 30.0)
    assert s.tick(35.0) == []  # still waiting, the two others keep 45 degrees
    orders = s.tick(41.0)
    assert {o.drone_id: o.sector for o in orders} == {
        1: (-45, -15), 2: (-15, 15), 3: (15, 45)}


def test_drop_target_recalls_its_attacker():
    s = station()
    s.on_sightings([see(2)], 1.0)
    orders = s.drop_target('A', 2.0)
    assert Order(2, Mode.RETURN) in orders


def test_a_drone_that_returns_is_told_its_sector_again_even_if_it_was_never_recalled():
    s = station()
    orders = s.on_returned(2, 5.0)
    assert 2 in [o.drone_id for o in orders if o.mode is Mode.PATROL]


def test_on_the_full_circle_a_drone_going_off_only_widens_its_two_neighbours():
    s = BaseStation(range(1, 13), BaseConfig(arc_deg=360.0))
    start = {o.drone_id: o.sector for o in s.tick(0.0)}
    assert start[1] == (-180.0, -150.0) and start[12] == (150.0, 180.0)
    orders = s.on_sightings([see(5)], 1.0)  # drone 5 sits at -45 deg
    assert engage_orders(orders) == [Order(5, Mode.ENGAGE, 'A')]
    patrol = {o.drone_id: o.sector for o in orders if o.mode is Mode.PATROL}
    assert patrol == {4: (-90.0, -45.0), 6: (-45.0, 0.0)}  # only these two were told anew


def test_a_target_seen_by_a_returning_defender_is_given_to_it():
    s = station()
    s.on_sightings([see(2, 'A')], 1.0)
    s.on_kill(2, 2.0)  # drone 2 is now RETURN
    assert mode(s, 2) is Mode.RETURN
    orders = s.on_sightings([see(2, 'B', t=3.0)], 3.0)
    assert engage_orders(orders) == [Order(2, Mode.ENGAGE, 'B')]
    assert mode(s, 2) is Mode.ENGAGE and s.drones[2].target == 'B'


def test_a_defender_past_the_leash_is_not_given_a_target():
    s = station(leash_m=400.0)
    s.on_sightings([see(2, 'A', rng=300.0)], 1.0)
    s.on_status(2, 420.0, 2.0)  # recalled past leash, still at 420 m
    assert mode(s, 2) is Mode.RETURN
    orders = s.on_sightings([see(1, 'B', t=3.0, rng=300.0)], 3.0)
    assert [o.drone_id for o in engage_orders(orders)] == [1]
    # Even if drone 2 itself spots a target while still outside the leash, it is not sent.
    orders = s.on_sightings([see(2, 'C', t=3.5, rng=300.0)], 3.5)
    assert engage_orders(orders) == []
    # Once back inside the leash, it becomes available again.
    orders = s.on_status(2, 350.0, 4.0)
    assert [o.drone_id for o in engage_orders(orders)] == [2]


def test_the_reserve_rule_counts_returning_defenders():
    s = station(reserve=1)
    s.on_sightings([see(1, 'A')], 1.0)
    s.on_sightings([see(2, 'B')], 2.0)
    s.on_kill(2, 3.0)  # drone 2 is RETURN, drone 3 is PATROL -> 2 available (> reserve 1)
    assert mode(s, 2) is Mode.RETURN and mode(s, 3) is Mode.PATROL
    orders = s.on_sightings([see(3, 'C', t=4.0, rng=FAR, confirmed=False)], 4.0)
    assert [o.drone_id for o in engage_orders(orders)] == [3]


def test_nearest_free_defender_is_picked_when_none_available_saw_it():
    s = station(reserve=0)
    s.on_status(1, 150.0, 0.5, position=(100.0, -100.0, -40.0))
    s.on_status(2, 150.0, 0.5, position=(150.0, 0.0, -40.0))
    s.on_status(3, 150.0, 0.5, position=(100.0, 100.0, -40.0))
    s.on_sightings([see(2, 'A', t=1.0)], 1.0)
    orders = s.on_sightings([Sighting(2, 'B', 2.0, 200.0, True, (110.0, 95.0, -40.0))], 2.0)
    assert [o.drone_id for o in engage_orders(orders)] == [3]


def test_called_off_defender_has_cooldown_on_the_same_target():
    s = station(reserve=0, reengage_cooldown_s=3.0)
    s.on_sightings([see(1, 'B'), see(3, 'C')], 0.5)
    s.on_sightings([see(2, 'A')], 1.0)
    s.on_target_lost(2, 2.0)
    # 1 s later, target A is sighted again by drone 2: still in cooldown, not sent back.
    assert engage_orders(s.on_sightings([see(2, 'A', t=3.0)], 3.0)) == []
    # After the cooldown expires, drone 2 can take A again.
    orders = s.on_sightings([see(2, 'A', t=5.5)], 5.5)
    assert [o.drone_id for o in engage_orders(orders)] == [2]


def test_engage_order_carries_predicted_position_velocity_and_track_id():
    s = station(reserve=0)
    orders = s.on_sightings([
        Sighting(2, 'T1', 1.0, 200.0, True,
                 target_position=(200.0, 0.0, -40.0),
                 target_velocity=(-4.0, 0.0, 0.0),
                 track_id=7, stamp=1.0),
    ], 1.5)
    engage = engage_orders(orders)[0]
    assert engage.target_position == (198.0, 0.0, -40.0)
    assert engage.target_velocity == (-4.0, 0.0, 0.0)
    assert engage.track_id == 7
    assert engage.stamp == 1.5


def test_two_targets_and_four_defenders_get_one_engager_each_then_one_helper_each():
    s = BaseStation([1, 2, 3, 4], BaseConfig(reserve=0, helpers=True))
    s.tick(0.0)
    orders = s.on_sightings([
        see(1, 'A', t=1.0, rng=200.0, confirmed=True),
        see(2, 'B', t=1.0, rng=250.0, confirmed=True),
    ], 1.0)
    assert s.targets['A'].owners == [1, 3]
    assert s.targets['B'].owners == [2, 4]
    assert {o.drone_id: o.target_id for o in engage_orders(orders)} == {
        1: 'A', 2: 'B', 3: 'A', 4: 'B'}


def test_new_unserved_target_steals_a_helper_and_kill_recalls_helper():
    s = BaseStation([1, 2, 3, 4], BaseConfig(reserve=0, helpers=True))
    s.tick(0.0)
    s.on_sightings([
        see(1, 'A', t=1.0, rng=200.0, confirmed=True),
        see(2, 'B', t=1.0, rng=250.0, confirmed=True),
    ], 1.0)
    # New target C appears while all 4 defenders are engaged: helper 4 moves from B to C.
    orders = s.on_sightings([see(1, 'C', t=2.0, rng=220.0, confirmed=True)], 2.0)
    assert engage_orders(orders) == [Order(4, Mode.ENGAGE, 'C')]
    assert s.targets['B'].owners == [2]
    assert s.targets['C'].owners == [4]
    # Primary engager 1 kills A: both 1 and helper 3 return.
    kill_orders = s.on_kill(1, 3.0)
    assert Order(1, Mode.RETURN) in kill_orders
    assert Order(3, Mode.RETURN) in kill_orders
    assert 'A' not in s.targets


def test_urgent_target_gets_a_helper_when_primary_engager_cannot_catch_before_base():
    s = BaseStation([1, 2, 3], BaseConfig(reserve=0, defender_speed_mps=6.0, helpers=True))
    s.tick(0.0)
    # Drone 1 is 60 m behind target A (at x=180, while A is at x=120 moving -5 m/s -> 24 s to base;
    # drone 1 at 6 m/s needs 60/(6-5)=60 s > 24 s!). Drone 2 is at (60, 50) (farther than D1,
    # ahead of A).
    s.on_status(1, 180.0, 0.5, position=(180.0, 0.0, -40.0))
    s.on_status(2, 78.1, 0.5, position=(60.0, 50.0, -40.0))
    s.on_status(3, 300.0, 0.5, position=(300.0, 0.0, -40.0))
    orders = s.on_sightings([
        Sighting(1, 'A', 1.0, 120.0, True,
                 target_position=(120.0, 0.0, -40.0),
                 target_velocity=(-5.0, 0.0, 0.0), stamp=1.0),
    ], 1.0)
    # Drone 1 is closest -> primary; A is urgent, so next-nearest free defender (drone 2) helps.
    assert s.targets['A'].owners == [1, 2]
    assert {o.drone_id for o in engage_orders(orders)} == {1, 2}


def test_reserve_blocks_helper_unless_target_is_confirmed_and_close():
    s = BaseStation([1, 2], BaseConfig(reserve=1, close_radius_m=100.0, helpers=True))
    s.tick(0.0)
    s.on_sightings([see(1, 'A', t=1.0, rng=200.0, confirmed=True)], 1.0)
    assert s.targets['A'].owners == [1]
    assert mode(s, 2) is Mode.PATROL  # held in reserve, not sent as helper while far
    orders = s.on_sightings([see(1, 'A', t=2.0, rng=90.0, confirmed=True)], 2.0)
    assert [o.drone_id for o in engage_orders(orders)] == [2]
    assert s.targets['A'].owners == [1, 2]


def test_helper_losing_target_returns_without_dropping_primary_engager():
    s = BaseStation([1, 2], BaseConfig(reserve=0, helpers=True))
    s.tick(0.0)
    s.on_sightings([see(1, 'A', t=1.0, rng=200.0, confirmed=True)], 1.0)
    assert s.targets['A'].owners == [1, 2]
    orders = s.on_target_lost(2, 2.0)
    assert Order(2, Mode.RETURN) in orders
    assert s.targets['A'].owners == [1]
    assert mode(s, 1) is Mode.ENGAGE


def test_neighbor_rotates_so_free_drone_helps_nearest_engager():
    # D1 engages T1 and sees T2 nearby; D2 is engaging T3 (closer to D2 initially, > switch_lock_m);
    # D3 is free on the far side. Instead of flying D3 all the way past D2 to T2, D2 rotates
    # to T2 and D3 takes T3.
    s = BaseStation([1, 2, 3], BaseConfig(reserve=0, switch_penalty_m=25.0, switch_lock_m=50.0))
    s.tick(0.0)
    s.on_status(1, 150.0, 0.5, position=(0.0, -100.0, -40.0))
    s.on_status(2, 150.0, 0.5, position=(0.0, 0.0, -40.0))
    s.on_status(3, 150.0, 0.5, position=(0.0, 100.0, -40.0))
    s.on_sightings([
        Sighting(1, 'T1', 1.0, 140.0, True, target_position=(100.0, -100.0, -40.0)),
        Sighting(2, 'T3', 1.0, 110.0, True, target_position=(100.0, 40.0, -40.0)),
    ], 1.0)
    assert s.targets['T1'].owners == [1]
    assert s.targets['T3'].owners == [2]

    orders = s.on_sightings([
        Sighting(1, 'T2', 2.0, 135.0, True, target_position=(100.0, -90.0, -40.0)),
    ], 2.0)
    assert s.targets['T1'].owners == [1]
    assert s.targets['T2'].owners == [2]
    assert s.targets['T3'].owners == [3]
    assert {(o.drone_id, o.target_id) for o in engage_orders(orders)} == {(2, 'T2'), (3, 'T3')}


def test_close_engager_is_locked_and_not_rotated_away():
    s = BaseStation([1, 2, 3], BaseConfig(reserve=0, switch_penalty_m=25.0, switch_lock_m=50.0))
    s.tick(0.0)
    s.on_status(1, 150.0, 0.5, position=(0.0, -100.0, -40.0))
    s.on_status(2, 150.0, 0.5, position=(70.0, 40.0, -40.0))  # 30 m from T3 (<= switch_lock_m)
    s.on_status(3, 150.0, 0.5, position=(0.0, 120.0, -40.0))
    s.on_sightings([
        Sighting(1, 'T1', 1.0, 140.0, True, target_position=(100.0, -100.0, -40.0)),
        Sighting(2, 'T3', 1.0, 110.0, True, target_position=(100.0, 40.0, -40.0)),
    ], 1.0)
    orders = s.on_sightings([
        Sighting(1, 'T2', 2.0, 135.0, True, target_position=(100.0, -90.0, -40.0)),
    ], 2.0)
    assert s.targets['T3'].owners == [2]
    assert s.targets['T2'].owners == [3]
    assert [(o.drone_id, o.target_id) for o in engage_orders(orders)] == [(3, 'T2')]


def test_six_drone_arc_shifts_neighbors_instead_of_sending_far_wing_across_map():
    # Six defenders spread along y = -250..+250. D1..D5 engage T1..T5; T6 appears near D1
    # while D6 is free at +250. Neighbors shift one step rather than flying D6 450 m across.
    import math
    s = BaseStation([1, 2, 3, 4, 5, 6], BaseConfig(reserve=0, switch_penalty_m=25.0, switch_lock_m=50.0))
    s.tick(0.0)
    ys = [-250.0, -150.0, -50.0, 50.0, 150.0, 250.0]
    for d, y in zip([1, 2, 3, 4, 5, 6], ys):
        s.on_status(d, math.hypot(100.0, y), 0.5, position=(100.0, y, -40.0))
    s.on_sightings([
        Sighting(1, 'T1', 1.0, 260.0, True, target_position=(220.0, -250.0, -40.0)),
        Sighting(2, 'T2', 1.0, 210.0, True, target_position=(220.0, -130.0, -40.0)),
        Sighting(3, 'T3', 1.0, 210.0, True, target_position=(220.0, -30.0, -40.0)),
        Sighting(4, 'T4', 1.0, 210.0, True, target_position=(220.0, 70.0, -40.0)),
        Sighting(5, 'T5', 1.0, 260.0, True, target_position=(220.0, 170.0, -40.0)),
    ], 1.0)
    s.on_sightings([
        Sighting(1, 'T6', 2.0, 250.0, True, target_position=(220.0, -210.0, -40.0)),
    ], 2.0)
    # D6 stays on the +y side taking T5 instead of crossing all the way to T6 at y=-210.
    assert s.targets['T5'].owners == [6]
    assert s.targets['T6'].owners != [6]
