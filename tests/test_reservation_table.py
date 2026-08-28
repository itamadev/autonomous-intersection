import pytest
from src.state.reservation_table import ReservationTable
from src.state.tile_time_pair import TileTimePair


@pytest.fixture
def table() -> ReservationTable:
    return ReservationTable()


@pytest.fixture
def simple_trajectory():
    return [TileTimePair(tile_id=1, timestep=10), TileTimePair(tile_id=2, timestep=11)]


def test_reserve_and_check(table, simple_trajectory):
    table.reserve("vehicle_A", simple_trajectory)
    assert table.owner(simple_trajectory[0]) == "vehicle_A"
    assert table.owner(simple_trajectory[1]) == "vehicle_A"


def test_no_conflict_on_empty_table(table, simple_trajectory):
    assert table.find_conflict(simple_trajectory) is None


def test_conflict_detected(table, simple_trajectory):
    table.reserve("vehicle_A", simple_trajectory)
    conflict = table.find_conflict(simple_trajectory)
    assert conflict is not None


def test_release_frees_slots(table, simple_trajectory):
    table.reserve("vehicle_A", simple_trajectory)
    freed = table.release("vehicle_A")
    assert freed == len(simple_trajectory)
    assert table.find_conflict(simple_trajectory) is None


def test_double_reserve_raises(table, simple_trajectory):
    table.reserve("vehicle_A", simple_trajectory)
    with pytest.raises(RuntimeError):
        table.reserve("vehicle_B", simple_trajectory)


def test_release_expired(table):
    past = [TileTimePair(tile_id=5, timestep=1)]
    future = [TileTimePair(tile_id=6, timestep=100)]
    table.reserve("vehicle_A", past)
    table.reserve("vehicle_B", future)
    freed = table.release_expired(current_timestep=50)
    assert freed == 1
    assert table.owner(past[0]) is None
    assert table.owner(future[0]) == "vehicle_B"


def test_occupancy(table, simple_trajectory):
    assert table.occupancy() == 0
    table.reserve("vehicle_A", simple_trajectory)
    assert table.occupancy() == len(simple_trajectory)
