from swarm_backend.swarm.base_station import BaseConfig, BaseStation, Mode, Order, Sighting

FAR = 900.0


def station(**config):
    s = BaseStation([1, 2, 3], BaseConfig(**config))
    s.tick(0.0)
    return s


def mode(s, drone):
    return s.drones[drone].mode


def test_start_gives_every_drone_a_30_degree_sector_with_may_start_true():
    s = BaseStation([1, 2, 3])
    orders = s.tick(0.0)
    assert {o.drone_id: o.sector for o in orders} == {
        1: (-45, -15), 2: (-15, 15), 3: (15, 45)}
    assert all(o.may_start for o in orders)
    assert s.tick(1.0) == []


def test_reserve_all_disables_may_start_for_detect_mode():
    s = BaseStation([1, 2, 3], BaseConfig(reserve=3, close_radius_m=-1.0))
    orders = s.tick(0.0)
    assert all(o.mode is Mode.PATROL and not o.may_start for o in orders)


def test_sightings_do_not_assign_targets_centrally():
    s = station()
    orders = s.on_sightings([Sighting(2, 'A', 1.0, FAR, True)], 1.0)
    assert orders == []
    assert mode(s, 2) is Mode.PATROL


def test_self_started_engager_is_tracked_and_neighbors_widen():
    s = station()
    orders = s.on_status(2, 200.0, 1.0, mode=Mode.ENGAGE)
    assert mode(s, 2) is Mode.ENGAGE
    assert [o for o in orders if o.mode is Mode.RETURN] == []
    patrol = {o.drone_id: o.sector for o in orders if o.mode is Mode.PATROL}
    assert patrol[1] == (-45, 0) and patrol[3] == (0, 45)


def test_attacker_past_the_leash_is_recalled():
    s = station()
    s.on_status(2, 900.0, 1.0, mode=Mode.ENGAGE)
    assert s.on_status(2, 950.0, 2.0, mode=Mode.ENGAGE) == []
    orders = s.on_status(2, 1100.0, 3.0, mode=Mode.ENGAGE)
    assert Order(2, Mode.RETURN) in orders
    assert mode(s, 2) is Mode.RETURN


def test_attacker_that_loses_target_or_kills_or_misses_alive_returns():
    s = station()
    s.on_status(1, 200.0, 1.0, mode=Mode.ENGAGE)
    assert Order(1, Mode.RETURN) in s.on_target_lost(1, 2.0)
    assert mode(s, 1) is Mode.RETURN

    s.on_status(2, 200.0, 1.0, mode=Mode.ENGAGE)
    assert Order(2, Mode.RETURN) in s.on_kill(2, 2.0)
    assert mode(s, 2) is Mode.RETURN

    s.on_status(3, 200.0, 1.0, mode=Mode.ENGAGE)
    assert Order(3, Mode.RETURN) in s.on_miss(3, drone_alive=True, target_inbound=True, now=2.0)
    assert mode(s, 3) is Mode.RETURN


def test_lost_attacker_on_miss_or_hit_widens_remaining_drones():
    s = station()
    s.on_status(2, 200.0, 1.0, mode=Mode.ENGAGE)
    orders = s.on_miss(2, drone_alive=False, target_inbound=True, now=2.0)
    assert mode(s, 2) is Mode.LOST
    assert [o for o in orders if o.mode is Mode.ENGAGE] == []
    assert s.on_kill(1, 3.0) == []

    s.on_status(1, 200.0, 4.0, mode=Mode.ENGAGE)
    s.on_hit(1, 5.0)
    assert mode(s, 1) is Mode.LOST


def test_returned_drone_gets_its_sector_back_after_resweep_delay():
    s = station(resweep_delay_s=10.0)
    s.on_status(2, 200.0, 1.0, mode=Mode.ENGAGE)
    s.on_target_lost(2, 2.0)
    s.on_returned(2, 30.0)
    assert s.tick(35.0) == []
    orders = s.tick(41.0)
    assert {o.drone_id: o.sector for o in orders} == {
        1: (-45, -15), 2: (-15, 15), 3: (15, 45)}


def test_on_the_full_circle_a_drone_going_off_widens_only_its_two_neighbours():
    s = BaseStation(range(1, 13), BaseConfig(arc_deg=360.0))
    start = {o.drone_id: o.sector for o in s.tick(0.0)}
    assert start[1] == (-180.0, -150.0) and start[12] == (150.0, 180.0)
    orders = s.on_status(5, 200.0, 1.0, mode=Mode.ENGAGE)
    assert {o.drone_id: o.sector for o in orders if o.mode is Mode.PATROL} == {
        4: (-90.0, -45.0), 6: (-45.0, 0.0)}
