import pytest
from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.protocol import ReservationRequest, ReservationGrant, ReservationDeny, ReservationCancel
from src.state.tile_time_pair import TileTimePair


@pytest.fixture
def manager():
    return IntersectionManager(intersection_id="INT_01", policy=FIFOPolicy())


def make_request(vehicle_id: str, tiles) -> ReservationRequest:
    return ReservationRequest(
        vehicle_id=vehicle_id,
        length=4.5, width=2.0,
        arrival_time=10.0, speed=8.0,
        trajectory=tiles,
    )


def test_first_request_granted(manager):
    req = make_request("v1", [TileTimePair(1, 10)])
    result = manager.handle_request(req, current_time=9.0)
    assert isinstance(result, ReservationGrant)
    assert manager.grant_count == 1


def test_conflicting_request_denied(manager):
    tiles = [TileTimePair(1, 10)]
    manager.handle_request(make_request("v1", tiles), current_time=9.0)
    result = manager.handle_request(make_request("v2", tiles), current_time=9.0)
    assert isinstance(result, ReservationDeny)
    assert manager.deny_count == 1


def test_cancel_frees_slots(manager):
    tiles = [TileTimePair(1, 10)]
    grant = manager.handle_request(make_request("v1", tiles), current_time=9.0)
    assert isinstance(grant, ReservationGrant)

    cancel = ReservationCancel(vehicle_id="v1", request_id=grant.request_id)
    freed = manager.handle_cancel(cancel)
    assert freed == 1

    # v2 can now be granted the same slot
    result = manager.handle_request(make_request("v2", tiles), current_time=9.0)
    assert isinstance(result, ReservationGrant)


def test_denial_rate_calculation(manager):
    tiles_a = [TileTimePair(1, 10)]
    tiles_conflict = [TileTimePair(1, 10)]
    manager.handle_request(make_request("v1", tiles_a), current_time=9.0)
    manager.handle_request(make_request("v2", tiles_conflict), current_time=9.0)
    assert manager.denial_rate == pytest.approx(0.5)


def test_intersection_id_on_grant(manager):
    req = make_request("v1", [TileTimePair(2, 15)])
    grant = manager.handle_request(req, current_time=9.0)
    assert isinstance(grant, ReservationGrant)
    assert grant.intersection_id == "INT_01"
