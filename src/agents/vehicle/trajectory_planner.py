from __future__ import annotations
from typing import List
from ...state.tile_grid import TileGrid, TileTimePair
from ...state.vehicle_state import VehicleState


class TrajectoryPlanner:
    """
    Computes the set of (tile_id, timestep) pairs a vehicle will occupy
    as it traverses an intersection at a given speed.

    NOTE: The current implementation is a geometric approximation.
    A production version would use CARLA's waypoint API to trace the
    exact vehicle path through the intersection topology.

    TODO (once running on Ubuntu/Windows with CARLA):
      - Replace _estimate_tiles() with CARLA waypoint-based path tracing
      - Account for vehicle turning radius and lane curvature
      - Add a safety buffer (inflate vehicle bounding box by margin)
    """

    def __init__(self, tile_grid: TileGrid, tick_duration: float = 0.05) -> None:
        self._grid = tile_grid
        self._tick_duration = tick_duration     # seconds per simulation tick

    def plan(
        self,
        state: VehicleState,
        arrival_timestep: int,
        intersection_entry_tile: int,
        intersection_exit_tile: int,
    ) -> List[TileTimePair]:
        """
        Returns the trajectory as a list of TileTimePairs.

        Args:
            state:                   Current vehicle state (for speed/dimensions)
            arrival_timestep:        Tick at which the vehicle reaches the intersection
            intersection_entry_tile: First tile_id inside the intersection
            intersection_exit_tile:  Last tile_id the vehicle will occupy
        """
        tiles = self._estimate_tiles(intersection_entry_tile, intersection_exit_tile)
        trajectory = []
        for i, tile_id in enumerate(tiles):
            trajectory.append(TileTimePair(tile_id=tile_id, timestep=arrival_timestep + i))
        return trajectory

    def _estimate_tiles(self, entry: int, exit_: int) -> List[int]:
        """
        Approximate the path as a straight line between entry and exit tiles.
        Returns a list of tile_ids along the path.

        TODO: replace with proper path interpolation using CARLA waypoints.
        """
        if entry == exit_:
            return [entry]

        entry_row, entry_col = self._grid.tile_coords(entry)
        exit_row, exit_col = self._grid.tile_coords(exit_)

        tiles = []
        steps = max(abs(exit_row - entry_row), abs(exit_col - entry_col))
        for i in range(steps + 1):
            t = i / steps if steps > 0 else 0
            row = round(entry_row + t * (exit_row - entry_row))
            col = round(entry_col + t * (exit_col - entry_col))
            tile_id = self._grid.tile_id(row, col)
            if tile_id not in tiles:
                tiles.append(tile_id)
        return tiles

    def arrival_timestep(self, current_time: float, distance_to_intersection: float, speed: float) -> int:
        """
        Estimate the tick at which the vehicle will arrive at the intersection.
        Returns 0 if speed is zero (vehicle is stationary).
        """
        if speed <= 0:
            return 0
        time_to_arrival = distance_to_intersection / speed
        return int((current_time + time_to_arrival) / self._tick_duration)
