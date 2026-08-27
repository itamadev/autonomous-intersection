from __future__ import annotations
from typing import List, Optional, Tuple


class TileGrid:
    """
    Divides an intersection area into an N×N grid of tiles.

    Granularity trade-off:
      - Finer grid  → safer (fewer false conflicts) but O(N²) conflict checks
      - Coarser grid → faster but may block vehicles that could safely co-exist

    Default: 10×10.  Configurable via simulation_config.yaml.
    """

    def __init__(
        self,
        rows: int = 10,
        cols: int = 10,
        tile_size_m: float = 2.2,
    ) -> None:
        """
        Args:
            rows, cols:  Grid dimensions.
            tile_size_m: Edge length of one tile in metres. The default 2.2m
                         over a 10x10 grid spans 22m, which covers the 20.8m
                         junction box netconvert generates for a 4-way, 2-lane
                         intersection — the same figure simulation_config.yaml
                         ships. A grid smaller than the junction is worse than
                         a coarse one: plan_from_path drops the samples that
                         fall outside it, so the parts of a crossing the grid
                         does not reach are simply never reserved. One tile is
                         still narrower than a vehicle, so the approximation
                         never under-reserves the space it does cover.
        """
        if rows <= 0 or cols <= 0:
            raise ValueError("Grid dimensions must be positive integers.")
        if tile_size_m <= 0:
            raise ValueError("tile_size_m must be positive.")
        self.rows = rows
        self.cols = cols
        self.tile_size_m = tile_size_m
        self.total_tiles = rows * cols

    @property
    def extent_m(self) -> Tuple[float, float]:
        """Physical size of the grid as (width_m, height_m)."""
        return self.cols * self.tile_size_m, self.rows * self.tile_size_m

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

    def tile_id_from_xy(
        self,
        x: float,
        y: float,
        centre_x: float = 0.0,
        centre_y: float = 0.0,
    ) -> Optional[int]:
        """
        Map a world coordinate onto a tile, for a grid centred on an
        intersection at (centre_x, centre_y).

        Returns None when the point falls outside the grid — callers treat that
        as "not inside this intersection" rather than an error, because a
        traced path legitimately starts and ends beyond the junction box.
        """
        width_m, height_m = self.extent_m
        col = int((x - centre_x + width_m / 2.0) // self.tile_size_m)
        row = int((y - centre_y + height_m / 2.0) // self.tile_size_m)
        if not (0 <= row < self.rows and 0 <= col < self.cols):
            return None
        return row * self.cols + col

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
