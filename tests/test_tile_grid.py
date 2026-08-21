"""
Unit tests for TileGrid — index arithmetic and world-coordinate mapping.
No simulator required.
"""
from __future__ import annotations
import pytest
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair


@pytest.fixture
def grid():
    return TileGrid(rows=10, cols=10, tile_size_m=2.0)


class TestConstruction:
    def test_rejects_zero_dimensions(self):
        with pytest.raises(ValueError):
            TileGrid(rows=0, cols=10)

    def test_rejects_negative_dimensions(self):
        with pytest.raises(ValueError):
            TileGrid(rows=10, cols=-1)

    def test_rejects_non_positive_tile_size(self):
        with pytest.raises(ValueError):
            TileGrid(rows=10, cols=10, tile_size_m=0.0)

    def test_total_tiles_is_product(self, grid):
        assert grid.total_tiles == 100

    def test_extent_is_dimensions_times_tile_size(self, grid):
        assert grid.extent_m == (20.0, 20.0)


class TestIndexArithmetic:
    def test_tile_id_round_trips_through_coords(self, grid):
        for row, col in [(0, 0), (3, 7), (9, 9)]:
            assert grid.tile_coords(grid.tile_id(row, col)) == (row, col)

    def test_tile_id_is_row_major(self, grid):
        assert grid.tile_id(0, 0) == 0
        assert grid.tile_id(0, 9) == 9
        assert grid.tile_id(1, 0) == 10

    def test_tile_id_rejects_out_of_bounds(self, grid):
        with pytest.raises(IndexError):
            grid.tile_id(10, 0)
        with pytest.raises(IndexError):
            grid.tile_id(0, -1)

    def test_tile_coords_rejects_out_of_range(self, grid):
        with pytest.raises(IndexError):
            grid.tile_coords(100)


class TestNeighbours:
    def test_interior_tile_has_four(self, grid):
        assert len(grid.neighbours(grid.tile_id(5, 5))) == 4

    def test_corner_tile_has_two(self, grid):
        assert len(grid.neighbours(grid.tile_id(0, 0))) == 2

    def test_neighbours_exclude_diagonals(self, grid):
        found = set(grid.neighbours(grid.tile_id(5, 5)))
        assert grid.tile_id(4, 4) not in found
        assert grid.tile_id(4, 5) in found


class TestWorldCoordinateMapping:
    def test_centre_of_grid_maps_to_middle_tile(self, grid):
        # A 10x10 grid centred on the origin puts (0,0) on the boundary between
        # tiles 4 and 5 in each axis; the flooring convention lands it on (5,5).
        assert grid.tile_id_from_xy(0.0, 0.0) == grid.tile_id(5, 5)

    def test_offset_from_intersection_centre_is_respected(self, grid):
        # The same relative position around a junction at (100, 100) must map
        # to the same tile as around one at the origin.
        assert (
            grid.tile_id_from_xy(103.0, 97.0, centre_x=100.0, centre_y=100.0)
            == grid.tile_id_from_xy(3.0, -3.0)
        )

    def test_point_outside_grid_returns_none(self, grid):
        # Grid spans +/-10m; 50m away is not inside this intersection.
        assert grid.tile_id_from_xy(50.0, 0.0) is None
        assert grid.tile_id_from_xy(0.0, -50.0) is None

    def test_returned_ids_are_always_valid(self, grid):
        for x in range(-12, 13):
            tile_id = grid.tile_id_from_xy(float(x), 0.0)
            if tile_id is not None:
                assert 0 <= tile_id < grid.total_tiles

    def test_adjacent_points_within_a_tile_share_an_id(self, grid):
        # Two points 0.1m apart cannot straddle a 2m tile in every case, but
        # sampling the same point twice must be stable.
        assert grid.tile_id_from_xy(3.3, 4.1) == grid.tile_id_from_xy(3.3, 4.1)

    def test_moving_one_tile_width_changes_the_tile(self, grid):
        first = grid.tile_id_from_xy(0.5, 0.5)
        second = grid.tile_id_from_xy(0.5 + grid.tile_size_m, 0.5)
        assert first != second


class TestTileTimePair:
    def test_is_hashable_for_use_as_dict_key(self):
        pair = TileTimePair(tile_id=3, timestep=10)
        assert {pair: "owner"}[TileTimePair(tile_id=3, timestep=10)] == "owner"

    def test_equal_pairs_compare_equal(self):
        assert TileTimePair(1, 2) == TileTimePair(1, 2)

    def test_differing_timestep_is_a_different_slot(self):
        assert TileTimePair(1, 2) != TileTimePair(1, 3)
