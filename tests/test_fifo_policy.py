import pytest
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.state.reservation_table import ReservationTable
from src.state.tile_time_pair import TileTimePair
from src.protocol import ReservationRequest, ReservationGrant, ReservationDeny


@pytest.fixture
def policy():
    return FIFOPolicy()


def make_request(vehicle_id: str, tiles) -> ReservationRequest:
    return ReservationRequest(
        vehicle_id=vehicle_id,
        length=4.5,
        width=2.0,
        arrival_time=10.0,
        speed=8.0,
        trajectory=tiles,
    )


def test_grant_on_empty_table(policy):
    table = ReservationTable()
    trajectory = [TileTimePair(tile_id=1, timestep=10)]
    request = make_request("vehicle_A", trajectory)
    result = policy.evaluate(request, table, current_time=9.0)
    assert isinstance(result, ReservationGrant)
    assert result.vehicle_id == "vehicle_A"


def test_deny_on_conflict(policy):
    table = ReservationTable()
    trajectory = [TileTimePair(tile_id=1, timestep=10)]
    table.reserve("vehicle_X", trajectory)

    request = make_request("vehicle_B", trajectory)
    result = policy.evaluate(request, table, current_time=9.0)
    assert isinstance(result, ReservationDeny)
    assert result.vehicle_id == "vehicle_B"


def test_grant_contains_correct_speed_profile(policy):
    table = ReservationTable()
    trajectory = [TileTimePair(tile_id=i, timestep=10 + i) for i in range(5)]
    request = make_request("vehicle_A", trajectory)
    result = policy.evaluate(request, table, current_time=9.0)
    assert isinstance(result, ReservationGrant)
    assert len(result.speed_profile) == len(trajectory)
    assert all(s == request.speed for s in result.speed_profile)


def test_deny_gives_retry_time(policy):
    """The window opens a buffer after the refusal, not after the arrival."""
    table = ReservationTable()
    trajectory = [TileTimePair(tile_id=5, timestep=20)]
    table.reserve("vehicle_X", trajectory)
    request = make_request("vehicle_B", trajectory)
    result = policy.evaluate(request, table, current_time=9.0)
    assert isinstance(result, ReservationDeny)
    assert result.earliest_retry_time == pytest.approx(10.0)
