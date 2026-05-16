from __future__ import annotations
from dataclasses import dataclass
from typing import List, Tuple


@dataclass(frozen=True)
class TileTimePair:
    """
    A single (tile_id, timestep) reservation slot.
    frozen=True makes it hashable — safe to use as a dict key.
    """
    tile_id: int
    timestep: int   # discrete simulation tick


class TileGrid:
    """
    Divides an intersection area into an N×N grid of tiles.

    Granularity trade-off:
      - Finer grid  → safer (fewer false conflicts) but O(N²) conflict checks
      - Coarser grid → faster but may block vehicles that could safely co-exist

    Default: 10×10.  Configurable via simulation_config.yaml.
    """

    def __init__(self, rows: int = 10, cols: int = 10) -> None:
        if rows <= 0 or cols <= 0:
            raise ValueError("Grid dimensions must be positive integers.")
        self.rows = rows
        self.cols = cols
        self.total_tiles = rows * cols

    def tile_id(self, row: int, col: int) -> int:
        """Convert (row, col) to a flat tile index."""
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            raise IndexError(f"({row}, {col}) is out of grid bounds {self.rows}×{self.cols}.")
        return row * self.cols + col

    def tile_coords(self, tile_id: int) -> Tuple[int, int]:
        """Convert a flat tile index back to (row, col)."""
        if not (0 <= tile_id < self.total_tiles):
            raise IndexError(f"tile_id {tile_id} out of range [0, {self.total_tiles}).")
        return divmod(tile_id, self.cols)

    def neighbours(self, tile_id: int) -> List[int]:
        """Return adjacent tile IDs (N/S/E/W — no diagonals)."""
        row, col = self.tile_coords(tile_id)
        candidates = [(row - 1, col), (row + 1, col), (row, col - 1), (row, col + 1)]
        return [
            self.tile_id(r, c)
            for r, c in candidates
            if 0 <= r < self.rows and 0 <= c < self.cols
        ]

    def __repr__(self) -> str:
        return f"TileGrid({self.rows}×{self.cols}, {self.total_tiles} tiles)"
