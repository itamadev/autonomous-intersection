"""
Unit tests for TrajectoryPlanner — path sweeping and arrival prediction.
Pure geometry and kinematics; no simulator required.
"""
from __future__ import annotations
from collections import Counter, defaultdict

import pytest
from src.agents.vehicle.trajectory_planner import TrajectoryPlanner
from src.state.tile_grid import TileGrid
from src.state.vehicle_state import VehicleState


TICK = 0.05
TILE_SIZE_M = 2.2


@pytest.fixture
def planner():
    # 10 x 2.2m = 22m, matching the junction box of the generated SUMO network.
    return TrajectoryPlanner(TileGrid(rows=10, cols=10, tile_size_m=TILE_SIZE_M), TICK)


def straight_crossing():
    """A west-to-east path straight through a junction centred on the origin."""
    return [(-11.0, -4.8), (11.0, -4.8)]


class TestPlanFromPath:
    def test_produces_a_trajectory_for_a_crossing(self, planner):
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        assert traj

    def test_rejects_degenerate_path(self, planner):
        assert planner.plan_from_path(
            [(0.0, 0.0)], centre_x=0.0, centre_y=0.0, arrival_time=1.0, speed=10.0
        ) == []

    def test_rejects_non_positive_speed(self, planner):
        assert planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=1.0, speed=0.0,
        ) == []

    def test_pairs_are_unique(self, planner):
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        assert len(traj) == len(set(traj))

    def test_sorted_by_timestep(self, planner):
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        assert [p.timestep for p in traj] == sorted(p.timestep for p in traj)

    def test_all_tile_ids_are_within_the_grid(self, planner):
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        assert all(0 <= p.tile_id < 100 for p in traj)

    def test_path_is_swept_not_merely_sampled_at_vertices(self, planner):
        """
        The two-point straight path has only two vertices, but the vehicle
        crosses every tile between them — a planner that reserved just the
        endpoints would leave the middle of the junction unprotected.
        """
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        columns = {planner._grid.tile_coords(p.tile_id)[1] for p in traj}
        assert len(columns) >= 9

    def test_width_is_swept_laterally(self, planner):
        """A vehicle is wider than a point: neighbouring rows must be held too."""
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        rows = {planner._grid.tile_coords(p.tile_id)[0] for p in traj}
        assert len(rows) >= 2

    def test_grid_is_positioned_around_the_intersection_centre(self, planner):
        """The same crossing at a distant junction yields the same tiles."""
        at_origin = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        shifted = [(x + 100.0, y + 100.0) for x, y in straight_crossing()]
        at_far_junction = planner.plan_from_path(
            shifted, centre_x=100.0, centre_y=100.0,
            arrival_time=10.0, speed=10.0,
        )
        assert {p.tile_id for p in at_origin} == {p.tile_id for p in at_far_junction}

    def test_later_arrival_shifts_the_reservation_later(self, planner):
        early = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        late = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=20.0, speed=10.0,
        )
        assert min(p.timestep for p in late) > max(p.timestep for p in early)

    def test_path_missing_the_grid_reserves_nothing(self, planner):
        far_away = [(500.0, 500.0), (520.0, 500.0)]
        assert planner.plan_from_path(
            far_away, centre_x=0.0, centre_y=0.0, arrival_time=10.0, speed=10.0
        ) == []

    def test_a_crawling_vehicle_cannot_produce_an_unbounded_reservation(self, planner):
        """
        Tile occupancy is length/speed, which diverges as speed nears zero.
        Left uncapped this builds millions of pairs and hangs the run.
        """
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=0.001,
        )
        assert len(traj) < 20000


class TestArrivalTolerance:
    def test_reservation_spans_a_window_around_the_prediction(self, planner):
        """
        Real arrival drifts from the prediction, so a tile must be held for a
        window rather than an instant — otherwise two vehicles whose actual
        occupancies overlap can both be granted.
        """
        traj = planner.plan_from_path(
            straight_crossing(), centre_x=0.0, centre_y=0.0,
            arrival_time=10.0, speed=10.0,
        )
        first_tile = min(traj, key=lambda p: p.timestep).tile_id
        held = [p.timestep for p in traj if p.tile_id == first_tile]
        # 0.5s of slack each side at 20 ticks/s is 20 ticks of span.
        assert max(held) - min(held) >= 20


class TestTimeToCover:
    def test_cruising_vehicle_uses_constant_speed(self, planner):
        assert planner.time_to_cover(100.0, current_speed=10.0, cruise_speed=10.0) == 10.0

    def test_zero_distance_takes_no_time(self, planner):
        assert planner.time_to_cover(0.0, current_speed=0.0, cruise_speed=10.0) == 0.0

    def test_vehicle_from_rest_takes_longer_than_constant_speed(self, planner):
        """
        The bug this guards: a vehicle held at a stop line starts from rest, so
        distance/cruise_speed promises an arrival it cannot make. It then misses
        its slot, cancels, re-requests, and livelocks the queue.
        """
        accelerating = planner.time_to_cover(50.0, current_speed=0.0, cruise_speed=10.0)
        assert accelerating > 50.0 / 10.0

    def test_short_hop_from_rest_never_reaches_cruise_speed(self, planner):
        # 2m at 2.6 m/s^2 from rest: t = sqrt(2d/a) = sqrt(4/2.6) ~= 1.24s
        t = planner.time_to_cover(2.0, current_speed=0.0, cruise_speed=10.0)
        assert 1.2 < t < 1.3

    def test_faster_start_arrives_sooner(self, planner):
        from_rest = planner.time_to_cover(50.0, current_speed=0.0, cruise_speed=10.0)
        rolling = planner.time_to_cover(50.0, current_speed=5.0, cruise_speed=10.0)
        assert rolling < from_rest

    def test_zero_cruise_speed_never_arrives(self, planner):
        assert planner.time_to_cover(10.0, current_speed=0.0, cruise_speed=0.0) == float("inf")


class TestApproximatePlanning:
    """The straight-line fallback used when no road geometry is available."""

    def test_plan_covers_entry_to_exit(self, planner):
        state = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=8.0, heading=0.0)
        traj = planner.plan(state, arrival_timestep=100, intersection_entry_tile=0,
                            intersection_exit_tile=99)
        assert traj[0].tile_id == 0
        assert traj[-1].tile_id == 99

    def test_each_tile_is_held_for_as_long_as_it_is_occupied(self, planner):
        """
        A tile is reserved for every tick the vehicle is inside it, not for the
        single instant it arrives.

        Booking one tick per tile left the reservation exclusive in name only:
        two vehicles could hold the same tile a tick apart and cross together,
        so conflict detection never fired in a mock run at any demand.
        """
        state = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=8.0, heading=0.0)
        traj = planner.plan(state, 100, 0, 99)

        per_tile = Counter(p.tile_id for p in traj)
        crossing_ticks = TILE_SIZE_M / state.speed / planner.tick_duration
        assert min(per_tile.values()) > crossing_ticks, (
            "a tile is held for fewer ticks than it takes to cross"
        )

    def test_a_tile_is_held_over_consecutive_ticks(self, planner):
        """The hold is a window, not scattered instants."""
        state = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=8.0, heading=0.0)
        traj = planner.plan(state, 100, 0, 99)

        by_tile = defaultdict(list)
        for pair in traj:
            by_tile[pair.tile_id].append(pair.timestep)
        for ticks in by_tile.values():
            ticks.sort()
            assert ticks == list(range(ticks[0], ticks[0] + len(ticks)))

    def test_later_tiles_are_entered_later(self, planner):
        state = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=8.0, heading=0.0)
        traj = planner.plan(state, 100, 0, 99)

        entry = {}
        for pair in traj:
            entry[pair.tile_id] = min(entry.get(pair.tile_id, 10**9), pair.timestep)
        order = [entry[t] for t in dict.fromkeys(p.tile_id for p in traj)]
        assert order == sorted(order)
        assert order[0] == 100

    def test_a_slower_vehicle_holds_each_tile_longer(self, planner):
        slow = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=2.0, heading=0.0)
        fast = VehicleState("v2", x=0.0, y=0.0, z=0.0, speed=12.0, heading=0.0)
        held = lambda st: Counter(p.tile_id for p in planner.plan(st, 100, 0, 99))
        assert min(held(slow).values()) > min(held(fast).values())

    def test_a_stationary_vehicle_still_gets_a_bounded_plan(self, planner):
        """Speed 0 would divide by zero; a stopped vehicle still needs a slot."""
        state = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=0.0, heading=0.0)
        traj = planner.plan(state, 100, 0, 99)
        assert traj and len(traj) < 10_000

    def test_same_entry_and_exit_is_a_single_tile(self, planner):
        state = VehicleState("v1", x=0.0, y=0.0, z=0.0, speed=8.0, heading=0.0)
        traj = planner.plan(state, 100, 42, 42)
        assert {p.tile_id for p in traj} == {42}
        assert len(traj) > 1, "held for its occupancy, not a single instant"

    def test_arrival_timestep_scales_with_distance(self, planner):
        near = planner.arrival_timestep(0.0, distance_to_intersection=10.0, speed=10.0)
        far = planner.arrival_timestep(0.0, distance_to_intersection=100.0, speed=10.0)
        assert far > near

    def test_arrival_timestep_of_stationary_vehicle_is_zero(self, planner):
        assert planner.arrival_timestep(5.0, distance_to_intersection=10.0, speed=0.0) == 0
