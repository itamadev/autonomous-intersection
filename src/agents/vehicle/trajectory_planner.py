from __future__ import annotations
import math
from typing import List, Optional, Sequence, Tuple
from src.state.tile_grid import TileGrid
from src.state.vehicle_dimensions import (
    DEFAULT_VEHICLE_LENGTH_M,
    DEFAULT_VEHICLE_WIDTH_M,
)
from src.state.tile_time_pair import TileTimePair
from src.state.vehicle_state import VehicleState

# Lateral clearance added to each side of the vehicle when sweeping the path.
# Keeps two vehicles on adjacent, non-conflicting paths from being granted
# tiles that touch, which would be a near-miss in the real world.
_SAFETY_MARGIN_M = 0.3

# Matches the accel of the aim_vehicle vType in sumo/routes.rou.xml. Arrival
# predictions have to assume the same acceleration the simulator will apply,
# or every vehicle starting from rest misses the slot it reserved.
_DEFAULT_ACCELERATION_MS2 = 2.6

# Fraction of a tile to advance between samples along the path. At 0.5 the
# sample spacing is half a tile, so no tile the path crosses can be skipped.
_SAMPLE_FRACTION_OF_TILE = 0.5

# Slack, in seconds, added to each end of a tile's reserved window.
#
# A trajectory is planned from a predicted arrival time and a constant traversal
# speed, but a real vehicle drifts off that prediction: traffic ahead slows it,
# and the simulator's car-following model overrides the granted speed profile
# whenever holding it would be unsafe. Reserving only the predicted instant lets
# two vehicles whose real occupancies overlap both be granted, because their
# predicted ones did not. Reserving a window around it absorbs that drift.
#
# This is deliberately the same magnitude as VehicleAgent's late-arrival
# threshold: a vehicle that drifts further than this cancels and re-requests
# rather than relying on the padding.
_DEFAULT_ARRIVAL_TOLERANCE_S = 0.5

# Longest a single tile may be held by one vehicle. A crossing at any plausible
# speed takes a couple of seconds; anything beyond this means the planning speed
# was degenerate, and the cap keeps that from turning into a reservation
# spanning tens of thousands of ticks.
_MAX_TILE_OCCUPANCY_S = 5.0

# Speed assumed when planning for a vehicle reported as stationary. Dividing by
# its actual speed would be a division by zero, and a stopped vehicle still has
# to be given a crossing it can be released into.
_DEFAULT_PLANNING_SPEED_MS = 8.0

# Slack added before flooring a time into a tick index, as a fraction of the
# index itself. A tick duration of 0.05 has no exact binary representation, so an
# accumulated clock reads 0.3 at the simulator's tick 6 and 0.3 / 0.05 is
# 5.999999999999999.
#
# Relative, not absolute, because the clock's drift accumulates: the simulator
# adds one tick duration per step and never resets between scenarios, so by 657 s
# the error has grown past a fixed 1e-9 and every index goes back to being one
# low. A run of `--all` reaches 2400 s and `--all --repeats 3` reaches 7200, so
# an absolute slack stops working for most of a real study.
#
# At the far end of a long run this is still a slack of about a millionth of a
# tick, so it only ever rescues a value that should have been on the boundary.
_TICK_ROUNDING_EPSILON = 1e-9


class TrajectoryPlanner:
    """
    Computes the set of (tile_id, timestep) pairs a vehicle will occupy
    as it traverses an intersection.

    Two planning modes share the same tile/time output:

      plan_from_path()  — the live mode. Sweeps the real path the simulator
                          reports through the junction, so turns follow their
                          actual curve rather than a straight line.

      plan()            — the geometric approximation used by SimMock runs,
                          where no road geometry exists to trace.

    Both inflate the swept path by half the vehicle width plus a safety margin,
    and hold each tile for as long as the vehicle body covers it, so a
    reservation describes the space-time volume of the whole vehicle rather
    than of a point.
    """

    def __init__(
        self,
        tile_grid: TileGrid,
        tick_duration: float = 0.05,
        arrival_tolerance_s: float = _DEFAULT_ARRIVAL_TOLERANCE_S,
    ) -> None:
        """
        Args:
            tile_grid:           Grid the crossing path is mapped onto.
            tick_duration:       Seconds per simulation tick.
            arrival_tolerance_s: Slack added to each end of a tile's reserved
                                 window. Should match VehicleAgent's
                                 late-arrival threshold: a vehicle that drifts
                                 further than the padding cancels instead, and
                                 if the two disagree there is either a gap where
                                 nothing protects the tile or a vehicle that
                                 cancels while still inside its own reservation.
        """
        self._grid = tile_grid
        self._tick_duration = tick_duration     # seconds per simulation tick
        self._arrival_tolerance_s = arrival_tolerance_s

    @property
    def tick_duration(self) -> float:
        """Seconds per simulation tick — the resolution of every timestep index."""
        return self._tick_duration

    # ------------------------------------------------------------------
    # Live planning — from simulator path geometry
    # ------------------------------------------------------------------

    def plan_from_path(
        self,
        path: Sequence[Tuple[float, float]],
        centre_x: float,
        centre_y: float,
        arrival_time: float,
        speed: float,
        vehicle_length: float = DEFAULT_VEHICLE_LENGTH_M,
        vehicle_width: float = DEFAULT_VEHICLE_WIDTH_M,
    ) -> List[TileTimePair]:
        """
        Build a trajectory from the world-coordinate polyline the vehicle will
        follow across a junction.

        Args:
            path:           Ordered (x, y) points through the junction, as
                            reported by ISimInterface.junction_path().
            centre_x/y:     World coordinates of the intersection centre — the
                            tile grid is centred on this point.
            arrival_time:   Simulation time (seconds) at which the vehicle
                            reaches the first point of the path.
            speed:          Traversal speed in m/s.
            vehicle_length: Used to hold each tile for the time the body covers it.
            vehicle_width:  Half of this, plus the safety margin, is swept laterally.

        Returns:
            Sorted, de-duplicated TileTimePairs. Empty if the path misses the
            grid entirely or the speed is not positive.
        """
        if len(path) < 2 or speed <= 0:
            return []

        half_width = vehicle_width / 2.0 + _SAFETY_MARGIN_M
        # length/speed diverges as speed approaches zero, and each extra second
        # multiplies out across every sampled point. Capping it keeps a slow or
        # stalled vehicle from generating an unbounded reservation instead of a
        # crossing plan.
        body_duration = min(vehicle_length / speed, _MAX_TILE_OCCUPANCY_S)
        step_m = self._grid.tile_size_m * _SAMPLE_FRACTION_OF_TILE
        # Rounded, not truncated: the tolerance is a duration being counted
        # in ticks, and the same float error that misnames a timestep drops
        # a whole tick from each end of every window when the division
        # lands just under an integer.
        tolerance_ticks = round(self._arrival_tolerance_s / self._tick_duration)

        occupied: set[TileTimePair] = set()

        for x, y, normal, distance in self._sample_path(path, step_m):
            entry_time = arrival_time + distance / speed
            first_tick = self.timestep_at(entry_time) - tolerance_ticks
            last_tick = (
                self.timestep_at(entry_time + body_duration) + tolerance_ticks
            )

            nx, ny = normal
            for offset in (-half_width, 0.0, half_width):
                tile_id = self._grid.tile_id_from_xy(
                    x + nx * offset, y + ny * offset, centre_x, centre_y
                )
                if tile_id is None:
                    continue
                for tick in range(first_tick, last_tick + 1):
                    occupied.add(TileTimePair(tile_id=tile_id, timestep=tick))

        return sorted(occupied, key=lambda p: (p.timestep, p.tile_id))

    @staticmethod
    def _sample_path(
        path: Sequence[Tuple[float, float]],
        step_m: float,
    ) -> List[Tuple[float, float, Tuple[float, float], float]]:
        """
        Walk the polyline at fixed intervals.

        Yields (x, y, unit_normal, distance_travelled) per sample. The normal is
        perpendicular to the local direction of travel, which is the direction
        the vehicle's width extends into.
        """
        samples: List[Tuple[float, float, Tuple[float, float], float]] = []
        travelled = 0.0

        # Deliberately ragged: pairs each point with its successor, so the
        # second sequence is one shorter and stops the walk at the last point.
        for (x0, y0), (x1, y1) in zip(path, path[1:], strict=False):
            dx, dy = x1 - x0, y1 - y0
            segment_length = math.hypot(dx, dy)
            if segment_length == 0:
                continue

            ux, uy = dx / segment_length, dy / segment_length
            normal = (-uy, ux)

            walked = 0.0
            while walked < segment_length:
                samples.append(
                    (x0 + ux * walked, y0 + uy * walked, normal, travelled + walked)
                )
                walked += step_m
            travelled += segment_length

        # Always include the final point so the exit tile is never missed.
        last_x, last_y = path[-1]
        if samples:
            samples.append((last_x, last_y, samples[-1][2], travelled))
        return samples

    # ------------------------------------------------------------------
    # Approximate planning — used when no road geometry is available
    # ------------------------------------------------------------------

    def plan(
        self,
        state: VehicleState,
        arrival_timestep: int,
        intersection_entry_tile: int,
        intersection_exit_tile: int,
        speed: Optional[float] = None,
    ) -> List[TileTimePair]:
        """
        Approximate the trajectory as a straight tile-to-tile crossing.

        Used for SimMock runs, where there is no road network to trace. Live
        SUMO runs use plan_from_path() instead.

        The path is a straight line rather than the real curve, but each tile is
        held for as long as the vehicle is inside it, exactly as plan_from_path
        does. That is what the reservation protocol depends on; approximating
        the geometry is fine, approximating the occupancy is not.

        Args:
            state:                   Current vehicle state (for speed/dimensions)
            arrival_timestep:        Tick at which the vehicle reaches the intersection
            intersection_entry_tile: First tile_id inside the intersection
            intersection_exit_tile:  Last tile_id the vehicle will occupy
            speed:                   Speed the crossing is planned at. Defaults
                                     to the vehicle's current speed, which is
                                     what this used to read unconditionally — so
                                     the floor its caller computes, precisely to
                                     avoid planning at a queued vehicle's crawl,
                                     never reached the tiles. The request
                                     declares this speed, so the tiles have to
                                     be timed at it or the two describe
                                     different crossings.
        """
        tiles = self._estimate_tiles(intersection_entry_tile, intersection_exit_tile)
        if speed is None:
            speed = state.speed
        if speed <= 0:
            speed = _DEFAULT_PLANNING_SPEED_MS

        # Ticks a tile is held: how long the vehicle is inside it, plus the
        # length of its body clearing it — the same quantity plan_from_path
        # derives from the sampled path.
        #
        # Booking a single tick per tile made the reservation exclusive in name
        # only. A vehicle occupies a tile for several ticks, so two could hold
        # the same one a tick apart and cross together, and conflict detection
        # never fired: a mock run produced no denial at any demand, measured up
        # to fifty times the saturated rate.
        # Both terms are capped. Clamping only the body-clearance term left the
        # tile-crossing one free to diverge as speed approaches zero, which is
        # the unbounded reservation the cap exists to prevent: at 0.05 m/s a
        # single crossing spanned 8900 ticks — 445 s, longer than the scenario.
        crossing = min(self._grid.tile_size_m / speed, _MAX_TILE_OCCUPANCY_S)
        body = min(DEFAULT_VEHICLE_LENGTH_M / speed, _MAX_TILE_OCCUPANCY_S)
        dwell = max(1, int(round((crossing + body) / self._tick_duration)))
        ticks_between_tiles = max(1, int(round(crossing / self._tick_duration)))

        trajectory = []
        for i, tile_id in enumerate(tiles):
            entry = arrival_timestep + i * ticks_between_tiles
            trajectory.extend(
                TileTimePair(tile_id=tile_id, timestep=entry + offset)
                for offset in range(dwell + 1)
            )
        return trajectory

    def _estimate_tiles(self, entry: int, exit_: int) -> List[int]:
        """
        Approximate the path as a straight line between entry and exit tiles.
        Returns a list of tile_ids along the path.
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

    def timestep_at(self, seconds: float) -> int:
        """
        Tick index the simulation clock is on at this moment.

        `int(seconds / tick_duration)` is not that index. The division carries
        float error, and truncating it lands a tick low for roughly 40% of an
        accumulated clock — at the simulator's tick 6, whose clock reads 0.3,
        `int(0.3 / 0.05)` is 5. The clock's own error grows as it accumulates,
        so the slack that corrects for it has to grow with the index too.

        Reservation windows, arrival ticks and expiry were each derived that way
        from different float paths, so two of them could disagree by a tick: a
        slot could be freed while its vehicle was still inside it, and two
        vehicles whose real occupancies touch could be planned onto windows that
        did not.
        """
        index = seconds / self._tick_duration
        return math.floor(index + _TICK_ROUNDING_EPSILON * max(1.0, abs(index)))

    def time_to_cover(
        self,
        distance_m: float,
        current_speed: float,
        cruise_speed: float,
        acceleration: float = _DEFAULT_ACCELERATION_MS2,
    ) -> float:
        """
        Seconds for a vehicle to cover distance_m, accounting for acceleration.

        A constant-speed estimate is badly wrong for the case that matters most:
        a vehicle held at a stop line starts from rest, so dividing distance by
        its target speed promises an arrival it cannot possibly make. It then
        misses the slot it was granted, cancels, re-requests, and misses again —
        a livelock that keeps a queue permanently stationary.

        Models a straight acceleration up to cruise_speed, then constant speed.
        """
        if distance_m <= 0:
            return 0.0
        if cruise_speed <= 0:
            return float("inf")
        if current_speed >= cruise_speed or acceleration <= 0:
            return distance_m / max(current_speed, cruise_speed)

        ramp_time = (cruise_speed - current_speed) / acceleration
        ramp_distance = current_speed * ramp_time + 0.5 * acceleration * ramp_time**2

        if ramp_distance >= distance_m:
            # Still accelerating on arrival: solve ½at² + v₀t − d = 0 for t.
            discriminant = current_speed**2 + 2 * acceleration * distance_m
            return (math.sqrt(discriminant) - current_speed) / acceleration

        return ramp_time + (distance_m - ramp_distance) / cruise_speed
