"""
Unit tests for WebsterBaseline.
Baseline is pure Python — no simulator required.
"""
from __future__ import annotations
import pytest
from src.analytics.baseline import WebsterBaseline
from src.analytics.scenario_runner import make_scenario_runner
from src.analytics.traffic_density import DENSITY_SPAWN_RATES, TrafficDensity
from src.protocol import ReservationGrant, ReservationDeny
from src.state.tile_time_pair import TileTimePair
from src.protocol import ReservationRequest


def _make_request(vehicle_id: str = "v1", bearing: float = 90.0,
                  arrival_time: float = 10.0) -> ReservationRequest:
    return ReservationRequest(
        vehicle_id=vehicle_id,
        length=4.5,
        width=2.0,
        arrival_time=arrival_time,
        speed=8.0,
        trajectory=[TileTimePair(tile_id=1, timestep=10)],
        approach_bearing=bearing,
    )


# Compass bearings, degrees, 0 = North. The signal phases by direction of
# travel, so a test fixes a direction rather than a vehicle name.
NORTH, EAST, SOUTH, WEST = 0.0, 90.0, 180.0, 270.0


class TestWebsterCycleLength:
    def test_cycle_length_is_positive(self):
        b = WebsterBaseline(spawn_rate=200 / 3600)
        assert b.cycle_length > 0

    def test_heavier_density_gives_longer_cycle(self):
        light = WebsterBaseline(spawn_rate=200 / 3600)
        heavy = WebsterBaseline(spawn_rate=900 / 3600)
        assert heavy.cycle_length > light.cycle_length

    def test_cycle_length_components(self):
        b = WebsterBaseline(spawn_rate=0.0)
        # At zero flow: Y=0, L=8s → C = (12+5)/(1-0) = 17s
        assert b.cycle_length == pytest.approx(17.0, rel=0.01)

    def test_saturated_density_caps_y(self):
        # At very high flow, Y is capped at 0.95 to avoid infinity
        b = WebsterBaseline(spawn_rate=1200 / 3600)
        assert b.cycle_length < 1000  # should not blow up


class TestPhasePartitioning:
    """
    The property the signal must have: four phases, each serving exactly one
    direction, so no two crossing movements are ever green together and no
    phase greens nothing. Hashing an approach identifier satisfied neither.
    """

    def test_each_compass_direction_gets_its_own_phase(self):
        b = WebsterBaseline(spawn_rate=500 / 3600)
        phases = {b.phase_for_bearing(x) for x in (NORTH, EAST, SOUTH, WEST)}
        assert phases == {0, 1, 2, 3}

    def test_crossing_directions_never_share_a_phase(self):
        b = WebsterBaseline(spawn_rate=500 / 3600)
        assert b.phase_for_bearing(NORTH) != b.phase_for_bearing(EAST)
        assert b.phase_for_bearing(SOUTH) != b.phase_for_bearing(WEST)

    def test_every_phase_serves_some_direction(self):
        """A phase that greens nothing wastes a quarter of every cycle."""
        b = WebsterBaseline(spawn_rate=500 / 3600)
        served = {b.phase_for_bearing(float(d)) for d in range(0, 360, 5)}
        assert served == {0, 1, 2, 3}

    def test_vehicles_on_one_arm_share_a_phase(self):
        """Otherwise a lead vehicle holds its own queue on red."""
        b = WebsterBaseline(spawn_rate=500 / 3600)
        # Small heading jitter within one approach must not change the phase.
        assert b.phase_for_bearing(88.0) == b.phase_for_bearing(92.0)

    def test_bearing_wraps_at_north(self):
        b = WebsterBaseline(spawn_rate=500 / 3600)
        assert b.phase_for_bearing(359.0) == b.phase_for_bearing(1.0)

    def test_bearing_outside_0_360_is_normalised(self):
        b = WebsterBaseline(spawn_rate=500 / 3600)
        assert b.phase_for_bearing(450.0) == b.phase_for_bearing(90.0)
        assert b.phase_for_bearing(-90.0) == b.phase_for_bearing(270.0)

    def test_opposing_arms_are_not_green_together(self):
        """
        Split phasing: this configuration serves one arm at a time, so even
        opposing through movements are separated.
        """
        b = WebsterBaseline(spawn_rate=500 / 3600)
        assert b.phase_for_bearing(NORTH) != b.phase_for_bearing(SOUTH)


class TestWebsterSignalPhases:
    def test_green_on_arrival_returns_grant(self):
        b = WebsterBaseline(spawn_rate=200 / 3600)
        vehicle_phase = b.phase_for_bearing(EAST)
        green_time = vehicle_phase * b.green_duration + 0.1
        req = _make_request("v_green", bearing=EAST, arrival_time=green_time)
        result = b.handle_request(req, current_time=green_time)
        assert isinstance(result, ReservationGrant)
        assert result.vehicle_id == "v_green"

    def test_the_signal_is_read_on_arrival_not_on_request(self):
        """
        A driver 50 m back who sees green does not get to cross on it. Judging
        the request instead granted vehicles that would reach the line after
        their green had ended; they missed the slot, cancelled, and waited
        another full cycle, so queues grew for the whole run.
        """
        b = WebsterBaseline(spawn_rate=200 / 3600)
        vehicle_phase = b.phase_for_bearing(EAST)
        green_now = vehicle_phase * b.green_duration + 0.1
        arrives_in_red = green_now + b.green_duration + 0.1

        req = _make_request("v", bearing=EAST, arrival_time=arrives_in_red)
        assert isinstance(b.handle_request(req, current_time=green_now),
                          ReservationDeny)

    def test_a_retry_is_timed_to_arrive_in_green(self):
        b = WebsterBaseline(spawn_rate=200 / 3600)
        vehicle_phase = b.phase_for_bearing(EAST)
        red_arrival = ((vehicle_phase + 1) % 4) * b.green_duration + 0.1

        req = _make_request("v", bearing=EAST, arrival_time=red_arrival)
        deny = b.handle_request(req, current_time=0.0)
        assert isinstance(deny, ReservationDeny)

        # Asking again after waiting that long, the arrival lands in green.
        waited = deny.earliest_retry_time
        again = _make_request("v", bearing=EAST, arrival_time=red_arrival + waited)
        assert isinstance(b.handle_request(again, current_time=waited),
                          ReservationGrant)

    def test_red_phase_returns_deny(self):
        b = WebsterBaseline(spawn_rate=200 / 3600)
        req = _make_request("v_red", bearing=EAST)
        vehicle_phase = b.phase_for_bearing(EAST)
        # Place sim_time in a phase that is NOT this vehicle's green
        wrong_phase = (vehicle_phase + 1) % 4
        red_time = wrong_phase * b.green_duration + 0.1
        result = b.handle_request(req, current_time=red_time)
        assert isinstance(result, ReservationDeny)

    def test_deny_retry_time_is_in_future(self):
        b = WebsterBaseline(spawn_rate=200 / 3600)
        req = _make_request("v_red", bearing=EAST)
        vehicle_phase = b.phase_for_bearing(EAST)
        wrong_phase = (vehicle_phase + 1) % 4
        current_time = wrong_phase * b.green_duration + 0.1
        result = b.handle_request(req, current_time=current_time)
        assert isinstance(result, ReservationDeny)
        assert result.earliest_retry_time > current_time

    def test_grant_speed_profile_matches_request_speed(self):
        b = WebsterBaseline(spawn_rate=200 / 3600)
        vehicle_phase = b.phase_for_bearing(EAST)
        green_time = vehicle_phase * b.green_duration + 0.1
        req = _make_request("v_green", bearing=EAST, arrival_time=green_time)
        result = b.handle_request(req, current_time=green_time)
        assert isinstance(result, ReservationGrant)
        assert all(s == req.speed for s in result.speed_profile)

    def test_cycle_wraps_correctly(self):
        """Requests at sim_time = cycle_length + delta behave same as delta."""
        b = WebsterBaseline(spawn_rate=200 / 3600)
        req = _make_request("v1")
        t1 = 0.5
        t2 = b.cycle_length + 0.5
        r1 = b.handle_request(req, current_time=t1)
        r2 = b.handle_request(req, current_time=t2)
        assert type(r1) == type(r2)


class TestWebsterIntegration:
    def test_combined_baseline_run_produces_metrics(self):
        """Short baseline run through ScenarioRunner returns valid ScenarioMetrics."""
        config = {
            "simulation": {"tick_rate": 20},
            "tile_grid": {"rows": 10, "cols": 10},
            "scenario": {"duration_seconds": 2},
        }
        runner = make_scenario_runner(config)
        baseline = WebsterBaseline(spawn_rate=DENSITY_SPAWN_RATES[TrafficDensity.LIGHT])
        metrics = runner.run_scenario(
            TrafficDensity.LIGHT,
            "Webster",
            request_handler=baseline.handle_request,
        )
        assert metrics.policy_name == "Webster"
        assert metrics.scenario_name == "Light"
        assert metrics.total_grants >= 0
        assert metrics.total_denials >= 0
