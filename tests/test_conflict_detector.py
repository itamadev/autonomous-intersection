import pytest
from src.agents.intersection.conflict_detector import ConflictDetector
from src.state.reservation_table import ReservationTable
from src.state.tile_time_pair import TileTimePair


@pytest.fixture
def detector():
    return ConflictDetector()


@pytest.fixture
def table_with_vehicle_a():
    table = ReservationTable()
    table.reserve("vehicle_A", [
        TileTimePair(tile_id=3, timestep=5),
        TileTimePair(tile_id=4, timestep=6),
    ])
    return table


def test_no_conflict_on_empty_table(detector):
    table = ReservationTable()
    trajectory = [TileTimePair(tile_id=1, timestep=1)]
    assert detector.find_first_conflict(trajectory, table) is None


def test_conflict_found(detector, table_with_vehicle_a):
    trajectory = [TileTimePair(tile_id=3, timestep=5)]
    result = detector.find_first_conflict(trajectory, table_with_vehicle_a)
    assert result is not None
    pair, owner = result
    assert pair == TileTimePair(tile_id=3, timestep=5)
    assert owner == "vehicle_A"


def test_has_conflict_true(detector, table_with_vehicle_a):
    trajectory = [TileTimePair(tile_id=4, timestep=6)]
    assert detector.has_conflict(trajectory, table_with_vehicle_a)


def test_has_conflict_false(detector, table_with_vehicle_a):
    trajectory = [TileTimePair(tile_id=99, timestep=99)]
    assert not detector.has_conflict(trajectory, table_with_vehicle_a)


def test_same_tile_different_timestep_no_conflict(detector, table_with_vehicle_a):
    # Same tile but different tick — should be free
    trajectory = [TileTimePair(tile_id=3, timestep=99)]
    assert not detector.has_conflict(trajectory, table_with_vehicle_a)
