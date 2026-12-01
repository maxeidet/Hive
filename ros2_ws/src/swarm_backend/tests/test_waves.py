"""Several hostile drones at once (the scaled scenario): the seeded waves
(evaluation/arc_eval.make_wave), the surveillance world flying them (fly_wave, in the fast
simulation) and baseline_eval --hostiles writing a line per hostile."""
import json
import math

import pytest

from swarm_backend.config import load_config
from swarm_backend.evaluation import arc_eval
from swarm_backend.evaluation.arc_eval import TruthPoint, for_hostile, make_wave
from swarm_backend.scenarios import baseline_eval, common
from swarm_backend.scenarios.sim_surveillance import SimSurveillance
from swarm_backend.scenarios.surveillance import Leg, Options

SCALED = load_config(common.PKG / common.SCALED_CONFIG)
SURVEILLANCE = load_config(common.PKG / common.SURVEILLANCE_CONFIG)


# --- the waves -----------------------------------------------------------------------

def wave(seed=0, n=4, **kwargs):
    return make_wave(seed, n, 4.0, SCALED.intercept, SCALED.surveillance, **kwargs)


def test_a_wave_is_seeded():
    assert wave(seed=3) == wave(seed=3)
    assert [w.bearing_deg for w in wave(seed=3)] != [w.bearing_deg for w in wave(seed=4)]


def test_more_hostiles_keep_the_first_ones_where_they_were():
    two, five = wave(seed=7, n=2), wave(seed=7, n=5)
    assert [w.bearing_deg for w in two] == [w.bearing_deg for w in five[:2]]


def test_every_hostile_flies_straight_at_the_base_from_the_same_distance():
    base = SCALED.surveillance.base_position
    for w in wave(altitude=40.0):
        sc = w.scenario
        assert sc.target_goal == (base[0], base[1], -40.0)
        assert sc.target_start[2] == -40.0
        distance = math.hypot(sc.target_start[0] - base[0], sc.target_start[1] - base[1])
        assert distance == pytest.approx(
            SCALED.intercept.detect_range + SCALED.surveillance.arc_radius + arc_eval.APPROACH_M)
        # it starts at its bearing ...
        bearing = math.degrees(math.atan2(sc.target_start[1] - base[1],
                                          sc.target_start[0] - base[0]))
        assert (bearing - w.bearing_deg + 180) % 360 - 180 == pytest.approx(0.0, abs=1e-6)
        # ... in the sector of the defender it is built around
        lo, hi = arc_eval.sectors(range(6), 180.0, 6)[w.designated]
        assert lo <= w.bearing_deg <= hi


def test_bearings_cover_the_half_circle_and_stay_on_it():
    bearings = [w.bearing_deg for s in range(30) for w in wave(seed=s)]
    assert min(bearings) < -75 and max(bearings) > 75
    assert all(-90 <= b <= 90 for b in bearings)


def test_on_the_whole_circle_bearings_go_all_the_way_round():
    ring = SCALED.surveillance.__class__(**{**vars(SCALED.surveillance), 'arc_deg': 360.0,
                                            'drone_ids': tuple(range(1, 13))})
    bearings = [w.bearing_deg for s in range(30)
                for w in make_wave(s, 4, 4.0, SCALED.intercept, ring)]
    assert min(bearings) < -150 and max(bearings) > 150
    # the half circle's bearings are the circle's squeezed onto it, seed for seed
    assert [w.bearing_deg for w in make_wave(3, 4, 4.0, SCALED.intercept, ring)] == \
        pytest.approx([2 * w.bearing_deg for w in wave(seed=3)])


def test_stagger_sends_hostile_k_off_k_times_later():
    assert [w.delay for w in wave(n=3)] == [0.0, 0.0, 0.0]
    assert [w.delay for w in wave(n=3, stagger=5.0)] == [0.0, 5.0, 10.0]
    with pytest.raises(ValueError):
        wave(stagger=-1.0)
    with pytest.raises(ValueError):
        wave(n=0)


def test_each_hostile_is_scored_on_a_truth_with_only_it():
    truth = [TruthPoint(0.0, {}, {}, (1.0, 0.0, 0.0), {13: (1.0, 0.0, 0.0), 14: (2.0, 0.0, 0.0)}),
             TruthPoint(0.1, {}, {}, None, {14: (3.0, 0.0, 0.0)})]  # 13 is gone
    assert [p.hostile for p in for_hostile(truth, 14)] == [(2.0, 0.0, 0.0), (3.0, 0.0, 0.0)]
    assert [p.hostile for p in for_hostile(truth, 13)] == [(1.0, 0.0, 0.0), None]


# --- the world ---------------------------------------------------------------------------

def world(n, guidance='mpc'):
    w = SimSurveillance(SCALED, Options(detector='fake', hostiles=n, guidance=guidance),
                        quiet=True)
    w.setup()
    return w


def legs(w, hostiles, stagger=0.0, seed=0):
    out = []
    for k, h in enumerate(make_wave(seed, len(hostiles), 4.0, SCALED.intercept,
                                    SCALED.surveillance, altitude=40.0, stagger=stagger)):
        sc = h.scenario
        out.append(Leg(hostiles[k], (sc.target_start, sc.target_goal), sc.speed, h.delay))
    return out


def test_the_world_flies_the_first_n_hostiles_of_the_config():
    w = world(3)
    assert w.hostile_ids == (7, 8, 9)
    assert w.hostile_id == 7 and w.hostile is w.hostiles[7]
    with pytest.raises(RuntimeError, match='hostile drones asked for'):
        SimSurveillance(SCALED, Options(detector='fake', hostiles=7))
    with pytest.raises(RuntimeError):
        SimSurveillance(SURVEILLANCE, Options(detector='fake', hostiles=2))  # it has one


def test_a_wave_is_shot_down_one_by_one_and_every_killer_returns():
    w = world(3)
    flight = w.fly_wave(legs(w, w.hostile_ids))
    assert list(flight.hostiles) == [7, 8, 9]
    killers = [r.killer for r in flight.hostiles.values()]
    assert all(k is not None for k in killers), {
        h: min(j.closest for j in r.judges.values()) for h, r in flight.hostiles.items()}
    assert len(set(killers)) == 3  # three different defenders
    hits = sorted(r.t_done for r in flight.hostiles.values())
    assert hits[0] < hits[-1]  # not all at the same moment: the others flew on
    assert flight.t_end == pytest.approx(hits[-1])
    assert not w.present  # every hostile removed
    assert all(w.on_patrol(i) for i in w.alive())  # and every killer back on its slot
    assert flight.killer == flight.hostiles[7].killer  # the first leg's, as fly() gives


def test_stagger_holds_a_hostile_at_its_start_until_its_turn():
    w = world(2)
    two = legs(w, w.hostile_ids, stagger=20.0)
    start = two[1].points[0]
    moved = []
    original = w.observe_truth

    def watch(stamp, bodies, hostiles, cameras=None):
        if w.truth_log is not None and 8 in w.referees and hostiles.get(8) is not None:
            moved.append((stamp, math.dist(hostiles[8], start)))
        original(stamp, bodies, hostiles, cameras)
    w.observe_truth = watch
    flight = w.fly_wave(two)
    t0 = flight.t0
    waiting = [d for t, d in moved if t - t0 < 19.9]
    assert len(waiting) > 100 and max(waiting) < 0.5  # 20 s hovering at its start
    assert any(d > 5.0 for t, d in moved if t - t0 > 25.0)  # then off


def test_one_hostile_that_gets_through_is_removed_and_the_run_goes_on():
    # Pure pursuit in the fast simulation loses its targets: the hostiles reach the base.
    w = world(2, guidance='pursuit')
    flight = w.fly_wave(legs(w, w.hostile_ids, seed=1))
    for r in flight.hostiles.values():
        assert r.t_done is not None  # hit, or at the end of its track
        assert r.reached_goal == (r.killer is None)
    assert not w.present


def test_legs_must_be_hostiles_of_the_world_once_each():
    w = world(2)
    one = legs(w, (7,))[0]
    with pytest.raises(ValueError):
        w.fly_wave([])
    with pytest.raises(ValueError):
        w.fly_wave([one, one])
    with pytest.raises(ValueError):
        w.fly_wave([Leg(10, one.points, one.speed)])


# --- baseline_eval --hostiles ------------------------------------------------------------

def run(tmp_path, *args):
    return baseline_eval.main(['intercept', '--sim', '--quiet', '--speeds', '4',
                               '--altitude-offsets', '0', '--out', str(tmp_path), *args])


def test_baseline_eval_saves_one_line_per_hostile_and_the_wave_verdict(tmp_path, capsys):
    assert run(tmp_path, '--hostiles', '3', '--seeds', '0-1', '--stagger', '2') == 0
    rows = [json.loads(line) for line in open(tmp_path / 'intercept.jsonl')]
    assert len(rows) == 6
    for seed in (0, 1):
        wave_rows = [r for r in rows if r['seed'] == seed]
        assert [r['hostile_index'] for r in wave_rows] == [0, 1, 2]
        assert [r['hostile_id'] for r in wave_rows] == [7, 8, 9]
        assert [r['launch_delay'] for r in wave_rows] == [0.0, 2.0, 4.0]
        assert {r['hostiles'] for r in wave_rows} == {3}
        assert {r['stagger'] for r in wave_rows} == {2.0}
        defended = all(r['success'] for r in wave_rows)
        assert {r['base_defended'] for r in wave_rows} == {defended}
        assert all(r['defenders'] == 6 for r in wave_rows)
    out = capsys.readouterr().out
    assert 'on the half circle' in out and '2 waves' in out
    assert (tmp_path / 'summary.txt').exists()


def test_baseline_eval_skips_waves_already_flown(tmp_path, capsys):
    assert run(tmp_path, '--hostiles', '2', '--seeds', '0') == 0
    capsys.readouterr()
    assert run(tmp_path, '--hostiles', '2', '--seeds', '0') == 0
    assert 'already in' in capsys.readouterr().out
    assert run(tmp_path, '--hostiles', '3', '--seeds', '0') == 0  # another count is new
    assert len(open(tmp_path / 'intercept.jsonl').readlines()) == 2 + 3


@pytest.mark.parametrize('args', [
    ['--hostiles', '7', '--seeds', '0'],              # scaled.yaml has six
    ['--hostiles', '0', '--seeds', '0'],
    ['--hostiles', '2', '--sector', '2'],             # no sector starts on the circle
    ['--hostiles', '2', '--aspects', '30'],
    ['--stagger', '3', '--seeds', '0'],               # stagger needs --hostiles
])
def test_baseline_eval_rejects_waves_it_cannot_fly(tmp_path, args):
    with pytest.raises(SystemExit):
        run(tmp_path, *args)
