"""A single (tile, timestep) reservation slot."""
from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class TileTimePair:
    """
    A single (tile_id, timestep) reservation slot.
    frozen=True makes it hashable — safe to use as a dict key.
    """
    tile_id: int
    timestep: int   # discrete simulation tick
