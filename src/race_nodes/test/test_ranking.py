"""Unit tests for checkpoint lap counting, out-of-order rejection, and ranking."""

import math

from race_nodes.ranking import RaceTracker


def _drive_full_lap(tracker: RaceTracker, car: str, t_start: float, lap_duration: float) -> float:
    """Drive a car forward through CP0 (if not started), CP1, CP2, CP3, and CP0."""
    dt = lap_duration / 4.0
    t = t_start
    if not tracker.cars[car].started_timing:
        tracker.update_car_pose(car, (-0.5, -4.0), t)
        tracker.update_car_pose(car, (0.5, -4.0), t)  # Cross CP0 (+x)
    # Cross CP1 (+y)
    t += dt
    tracker.update_car_pose(car, (7.5, -0.5), t)
    tracker.update_car_pose(car, (7.5, 0.5), t)
    # Cross CP2 (-x)
    t += dt
    tracker.update_car_pose(car, (0.5, 4.0), t)
    tracker.update_car_pose(car, (-0.5, 4.0), t)
    # Cross CP3 (-y)
    t += dt
    tracker.update_car_pose(car, (-7.5, 0.5), t)
    tracker.update_car_pose(car, (-7.5, -0.5), t)
    # Cross CP0 (+x) to complete lap
    t += dt
    tracker.update_car_pose(car, (-0.5, -4.0), t)
    tracker.update_car_pose(car, (0.5, -4.0), t)
    return t


def test_lap_counting_in_order_and_finish() -> None:
    """Lap is counted only after gates 0, 1, 2, 3, 0 in order; car finishes after N laps."""
    tracker = RaceTracker(['player', 'ai1'], total_laps=2)

    t = _drive_full_lap(tracker, 'player', t_start=10.0, lap_duration=20.0)
    st = tracker.cars['player']
    assert st.laps_completed == 1
    assert st.finished is False
    assert math.isclose(st.last_lap_time, 20.0, abs_tol=1e-6)
    assert math.isclose(st.best_lap_time, 20.0, abs_tol=1e-6)

    t = _drive_full_lap(tracker, 'player', t_start=t, lap_duration=18.5)
    assert st.laps_completed == 2
    assert st.finished is True
    assert tracker.winner == 'player'
    assert math.isclose(st.last_lap_time, 18.5, abs_tol=1e-6)
    assert math.isclose(st.best_lap_time, 18.5, abs_tol=1e-6)
    assert math.isclose(st.total_time, 38.5, abs_tol=1e-6)


def test_skipped_and_backward_gates_ignored() -> None:
    """Driving backwards or skipping a gate does not advance checkpoints or score laps."""
    tracker = RaceTracker(['player'], total_laps=3)

    # Start timing across CP0
    tracker.update_car_pose('player', (-0.5, -4.0), 1.0)
    tracker.update_car_pose('player', (0.5, -4.0), 2.0)
    assert tracker.cars['player'].next_checkpoint == 1

    # Skip CP1 and try to cross CP2 directly -> must be ignored
    tracker.update_car_pose('player', (0.5, 4.0), 5.0)
    tracker.update_car_pose('player', (-0.5, 4.0), 6.0)
    assert tracker.cars['player'].next_checkpoint == 1
    assert tracker.cars['player'].laps_completed == 0

    # Cross CP1 backwards (-y instead of +y) -> must be ignored
    tracker.update_car_pose('player', (7.5, 0.5), 7.0)
    tracker.update_car_pose('player', (7.5, -0.5), 8.0)
    assert tracker.cars['player'].next_checkpoint == 1


def test_ranking_mixed_progress_and_ties() -> None:
    """Verify ranking order for finished cars, mixed checkpoints, and distance tie-breakers."""
    tracker = RaceTracker(['player', 'ai1', 'ai2'], total_laps=1)

    # ai2 finishes the 1-lap race in 19s
    _drive_full_lap(tracker, 'ai2', t_start=0.0, lap_duration=19.0)

    # player and ai1 both crossed CP0 and CP1 (next_checkpoint == 2),
    # but player is closer to CP2 midpoint (0, 4.0) than ai1
    for car, final_x in (('player', 1.0), ('ai1', 5.0)):
        tracker.update_car_pose(car, (-0.5, -4.0), 0.0)
        tracker.update_car_pose(car, (0.5, -4.0), 1.0)   # CP0
        tracker.update_car_pose(car, (7.5, -0.5), 4.0)
        tracker.update_car_pose(car, (7.5, 0.5), 5.0)    # CP1
        tracker.update_car_pose(car, (final_x, 4.0), 8.0)

    standings = tracker.compute_standings()
    assert [c.name for c in standings] == ['ai2', 'player', 'ai1']
    assert [c.position for c in standings] == [1, 2, 3]
    assert not tracker.all_finished()


def test_race_is_complete_only_after_every_car_finishes() -> None:
    tracker = RaceTracker(['player', 'ai1', 'ai2'], total_laps=1)

    _drive_full_lap(tracker, 'ai1', t_start=0.0, lap_duration=18.0)
    assert tracker.winner == 'ai1'
    assert not tracker.all_finished()

    _drive_full_lap(tracker, 'ai2', t_start=0.0, lap_duration=20.0)
    assert not tracker.all_finished()

    _drive_full_lap(tracker, 'player', t_start=0.0, lap_duration=22.0)
    assert tracker.all_finished()
    assert tracker.winner == 'ai1'
