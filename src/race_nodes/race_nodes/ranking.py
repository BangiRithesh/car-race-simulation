"""Pure lap-counting state machine and live race ranking logic."""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

from race_nodes.geometry import distance_2d, segment_crossed
from race_nodes.track import CHECKPOINT_GATES, CheckpointGate, Point2D


@dataclass
class CarRaceState:
    """Per-car lap timing, gate progression, and position state."""

    name: str
    position: int = 1
    laps_completed: int = 0
    next_checkpoint: int = 0
    last_lap_time: float = 0.0
    best_lap_time: float = 0.0
    total_time: float = 0.0
    finished: bool = False
    started_timing: bool = False
    lap_start_time: float = 0.0
    race_start_time: float = 0.0
    prev_pos: Optional[Point2D] = None
    curr_pos: Optional[Point2D] = None


class RaceTracker:
    """Tracks checkpoint gate crossings, lap completions, and live rankings for all cars."""

    def __init__(
        self,
        car_names: Sequence[str],
        total_laps: int = 3,
        gates: Sequence[CheckpointGate] = CHECKPOINT_GATES,
    ) -> None:
        self.total_laps = int(total_laps)
        self.gates: Tuple[CheckpointGate, ...] = tuple(gates)
        self.num_gates = len(self.gates)
        self.cars: Dict[str, CarRaceState] = {
            name: CarRaceState(name=name, position=idx + 1)
            for idx, name in enumerate(car_names)
        }
        self.winner: str = ''

    def update_car_pose(
        self,
        car_name: str,
        pos: Point2D,
        sim_time: float,
        is_racing: bool = True,
    ) -> Optional[str]:
        """Update a car's world position and evaluate gate crossings when `is_racing` is True.

        Returns the winner's name on the exact update where the first car finishes, else None.
        """
        if car_name not in self.cars:
            return None

        state = self.cars[car_name]
        prev = state.curr_pos
        state.prev_pos = prev
        state.curr_pos = pos

        if not is_racing or state.finished or prev is None:
            return None

        gate = self.gates[state.next_checkpoint]
        if not segment_crossed(prev, pos, gate.gate_a, gate.gate_b, gate.direction):
            return None

        new_winner: Optional[str] = None

        if state.next_checkpoint == 0:
            if not state.started_timing:
                # First forward crossing of CP0 starts lap 1 timing
                state.started_timing = True
                state.race_start_time = sim_time
                state.lap_start_time = sim_time
                state.next_checkpoint = 1 % self.num_gates
            else:
                # Completed a full lap (0 -> 1 -> 2 -> 3 -> 0)
                lap_time = max(0.0, sim_time - state.lap_start_time)
                state.laps_completed += 1
                state.last_lap_time = lap_time
                if state.best_lap_time <= 0.0 or lap_time < state.best_lap_time:
                    state.best_lap_time = lap_time
                state.total_time = max(0.0, sim_time - state.race_start_time)
                state.lap_start_time = sim_time

                if state.laps_completed >= self.total_laps:
                    state.finished = True
                    state.next_checkpoint = 0
                    if not self.winner:
                        self.winner = state.name
                        new_winner = state.name
                else:
                    state.next_checkpoint = 1 % self.num_gates
        else:
            state.next_checkpoint = (state.next_checkpoint + 1) % self.num_gates

        return new_winner

    def all_finished(self) -> bool:
        """Return True if every registered car has completed all laps."""
        return bool(self.cars) and all(c.finished for c in self.cars.values())

    def compute_standings(self) -> List[CarRaceState]:
        """Rank cars and assign 1-based positions according to section 8 rules.

        Ordering:
        1. Finished cars first, sorted by ascending finish total_time.
        2. Active cars sorted by (effective_laps_completed, gates_passed_in_lap) descending,
           with ties broken by smaller Euclidean distance to their next gate midpoint.
        """
        def _sort_key(car: CarRaceState) -> Tuple[int, float, int, int, float]:
            if car.finished:
                return (0, car.total_time, 0, 0, 0.0)

            # Determine how many checkpoints in the current lap have been cleared
            if not car.started_timing:
                gates_cleared = -1
            elif car.next_checkpoint == 0:
                gates_cleared = self.num_gates - 1
            else:
                gates_cleared = car.next_checkpoint - 1

            target_gate = self.gates[car.next_checkpoint]
            dist_to_next = (
                distance_2d(car.curr_pos, target_gate.midpoint)
                if car.curr_pos is not None
                else float('inf')
            )
            return (1, 0.0, -car.laps_completed, -gates_cleared, dist_to_next)

        ordered = sorted(self.cars.values(), key=_sort_key)
        for idx, car in enumerate(ordered):
            car.position = idx + 1
        return ordered
