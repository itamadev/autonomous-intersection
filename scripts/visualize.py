#!/usr/bin/env python3
"""
scripts/visualize.py — Real-time Autonomous Intersection Manager Visualization

Runs a self-contained 2D physics simulation using the project's real
IntersectionManager + FIFOPolicy. No simulator process required.

Usage:
    pip install -r requirements.txt
    python scripts/visualize.py
    python scripts/visualize.py --density light|moderate|heavy|saturated
    python scripts/visualize.py --speed 3          # 3x simulation speed
    python scripts/visualize.py --intersection INT_03

Controls:
    SPACE           pause / resume
    UP / DOWN       increase / decrease simulation speed (also + = and -)
    TAB / ] / .     switch to the next junction in the network
    [ / ,           switch to the previous junction
    1 - 9           jump straight to a junction, number row or keypad
                    (only as many as the network has)
    R               restart the current junction
    Q / ESC         quit

The bindings themselves live in the K_* constants below; control_legend() is
what the panel and the startup banner display, so those two cannot drift from
each other. This block is the one copy a reader sees before running it.
"""
from __future__ import annotations

import os
import sys
import math
import textwrap
import zlib
import random
import argparse
import itertools
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, str(Path(__file__).parent.parent))

import pygame

from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.protocol import ReservationRequest, ReservationGrant
from src.state.tile_grid import TileGrid
from src.state.tile_time_pair import TileTimePair
from src.analytics.data_collector import DataCollector
from src.config.config_error import ConfigError
from src.config.simulation_config import SimulationConfig
from src.network.mock_topology_loader import MockTopologyLoader
from src.network.topology import NetworkTopology
from src.network.topology_loader import make_topology_loader

# ---------------------------------------------------------------------------
# Layout & rendering constants
# ---------------------------------------------------------------------------
# The side panel grew a network map, and its last section is the controls
# legend. Height is chosen so that legend fits: once it ran past the bottom
# edge, the keys it documents became undiscoverable, which is indistinguishable
# from their not working. TestThePanelFitsInTheWindow holds this honest.
WIN_W, WIN_H         = 1100, 830
SIM_W                = 720          # left panel width
STATS_X              = SIM_W + 12   # stats panel x origin
STATS_W              = WIN_W - SIM_W - 24

GRID_ROWS            = 10
GRID_COLS            = 10
GRID_PX              = 340          # intersection grid in pixels
TILE_PX              = GRID_PX // GRID_ROWS   # 34 px per tile
GRID_OX              = (SIM_W - GRID_PX) // 2  # grid origin x (screen)
GRID_OY              = (WIN_H - GRID_PX) // 2  # grid origin y (screen)

# World-space constants (metres)
TILE_M               = 2.0          # each tile = 2 m
INTERSECTION_M       = GRID_ROWS * TILE_M   # 20 m
APPROACH_M           = 28.0         # spawn distance from intersection centre
PX_PER_M             = TILE_PX / TILE_M    # pixels per metre

VEHICLE_SPEED_MS     = 8.0          # m/s inside sim
TICKS_PER_TILE       = int(TILE_M / (VEHICLE_SPEED_MS * 0.05))  # ticks to cross one tile ≈ 5
TICK_DURATION        = 0.05         # seconds per simulation tick
# Ticks a refused vehicle waits before re-requesting. Mirrors the 1s retry
# buffer FIFOPolicy applies, so the panel shows the same deny/retry rhythm the
# measured simulation produces.
DENY_RETRY_TICKS     = 20

VEHICLE_LEN_M        = 4.5          # physical length for following-distance calc
MIN_FOLLOW_M         = 5.0          # stop if gap to car ahead falls below this
SLOW_FOLLOW_M        = 14.0         # start braking below this gap

SPARKLINE_WINDOW     = 100          # ticks per throughput bar
SPARKLINE_BARS       = 22           # bars kept in rolling window

# Spawn rates (vehicles per tick)
# The visualiser is an explainer, not a measurement. At the real sweep rates a
# viewer waits tens of seconds between arrivals and never sees a conflict, which
# is the one thing the protocol is here to show. Demand is scaled up so the
# junction is busy on the timescale someone actually watches it.
#
# Nothing measured is read from here: the reported results come from
# ScenarioRunner, which uses the rates in simulation_config.yaml unscaled.
#
# The figure is 3 rather than 10 because the junction's real capacity is now
# visible. While a request reserved a single instant per tile, the table looked
# roughly five times more permissive than the junction is, and 10x fitted. Once
# a tile is held for every tick a vehicle is inside it, 10x is well past
# saturation: 90%+ of requests refused, queues that never clear, and no
# crossings left to watch. At 3x the junction is busy, contention is visible,
# and traffic still flows.
DEMO_DEMAND_MULTIPLIER = 3

# Which of the network's intersections the window shows by default.
DEFAULT_INTERSECTION = "INT_01"

# Playback speed limits. The keys and --speed share them, so no route into the
# program can reach a speed the other route would refuse.
# Widest line the startup banner may contain. One number governs every line it
# prints: the box is drawn around its longest, so any line that skips the
# wrapping stretches the frame around all the others.
BANNER_WIDTH = 66

MIN_SPEED, MAX_SPEED = 0.5, 8.0
SPEED_STEP = 0.5

# Key bindings, named once and shared by the handler, the on-screen legend and
# the tests. The number row and the keypad both select a junction: a viewer who
# presses "2" does not care which "2" the keyboard sent.
K_QUIT           = pygame.K_q
K_ESCAPE         = pygame.K_ESCAPE
K_PAUSE          = pygame.K_SPACE
K_RESET          = pygame.K_r
K_NEXT_JUNCTION  = (pygame.K_TAB, pygame.K_RIGHTBRACKET, pygame.K_PERIOD)
K_PREV_JUNCTION  = (pygame.K_LEFTBRACKET, pygame.K_COMMA)
K_FASTER         = (pygame.K_UP, pygame.K_PLUS, pygame.K_EQUALS)
K_SLOWER         = (pygame.K_DOWN, pygame.K_MINUS)
NUMBER_KEYS      = (
    pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4,
    pygame.K_5, pygame.K_6, pygame.K_7, pygame.K_8, pygame.K_9,
)
KEYPAD_NUMBERS   = (
    pygame.K_KP1, pygame.K_KP2, pygame.K_KP3, pygame.K_KP4, pygame.K_KP5,
    pygame.K_KP6, pygame.K_KP7, pygame.K_KP8, pygame.K_KP9,
)


def control_legend(junction_count: int) -> List[Tuple[str, str]]:
    """
    The controls, as one list for the panel and the startup banner to share.

    The junction range is computed from how many junctions there actually are,
    because that comes from the config and the README invites editing it. A
    hardcoded "1-4" was wrong the moment a fifth junction was added: the key
    worked and nothing said so.

    ASCII only. The panel's monospace font has no arrow or multiplication
    glyphs, and a missing glyph renders as an empty box, which reads as a broken
    key rather than a missing character.

    Entries are kept short because the panel lays them out in two columns; a
    long one runs into its neighbour rather than wrapping.
    """
    highest = min(junction_count, len(NUMBER_KEYS))
    picker = "1" if highest <= 1 else f"1-{highest}"
    return [
        ("SPC", "pause"),
        ("UP/DN", "speed"),
        ("TAB/[ ]", "next/prev"),
        (picker, "pick junction"),
        ("R", "reset"),
        ("Q", "quit"),
    ]

# Arrivals per tick, from vehicles per hour.
DENSITY_RATES: Dict[str, float] = {
    name: veh_per_hour / 3600 * TICK_DURATION * DEMO_DEMAND_MULTIPLIER
    for name, veh_per_hour in (
        ("light", 200), ("moderate", 500), ("heavy", 900), ("saturated", 1400),
    )
}

# ---------------------------------------------------------------------------
# Colour palette  (R, G, B)
# ---------------------------------------------------------------------------
C_BG              = (18,  20,  24)
C_ROAD            = (42,  44,  50)
C_GRID_LINE       = (60,  62,  70)
C_TILE_FREE       = (35,  38,  46)   # intersection tiles
C_TILE_APPROACH   = (40,  43,  52)   # approach-road tiles (slightly lighter)
C_TILE_HOVER      = (50,  54,  62)
C_TEXT            = (220, 220, 228)
C_TEXT_MUTED      = (120, 124, 138)
C_DIVIDER         = (50,  52,  60)
C_LANE_MARK       = (44,  46,  56)   # same-direction lane dividers
C_STOP_LINE       = (200, 185,  60)  # stop-line yellow
C_PANEL           = (24,  26,  32)
C_MAP_ROAD        = (52,  55,  64)   # network mini-map links
C_MAP_NODE        = (96, 100, 112)   # an intersection that is not on screen
C_MAP_ACTIVE      = (80, 190, 255)   # the one that is

# Amber "something is waiting". Not a vehicle state: the manager answers every
# request within the tick it is made, so no vehicle is ever observably pending.
C_WAITING = (240, 190, 40)

STATE_COLORS = {
    "IDLE":       (140, 144, 158),
    "GRANTED":    ( 50, 195, 110),
    "DENIED":     (220,  60,  60),
    "CLEARING":   ( 60, 150, 230),
}

VEHICLE_PALETTE = [
    (255, 110, 110), (110, 215, 135), (100, 165, 255),
    (255, 185,  60), (195, 120, 255), ( 60, 220, 220),
    (255, 155, 200), (160, 220,  80), (255, 130,  60),
]

# Per-direction lane definitions.
# Straight outer / inner + right turn + left turn.
# Exit lanes must carry traffic in the EXIT direction:
#   north exit → col 3-4  (S-direction / northbound)
#   south exit → col 5-6  (N-direction / southbound)
#   east  exit → row 3-4  (W-direction / eastbound)
#   west  exit → row 5-6  (E-direction / westbound)
LANE_DEFS = {
    "N": [
        # straight outer / inner
        dict(spawn=(+3.0, -APPROACH_M), vel=(0, +1), tiles=[(r, 6) for r in range(10)]),
        dict(spawn=(+1.0, -APPROACH_M), vel=(0, +1), tiles=[(r, 5) for r in range(10)]),
        # right turn N→W: south on col 6, pivot (6,6), exit WEST on row 6 (westbound ✓)
        dict(spawn=(+3.0, -APPROACH_M), vel=(0, +1),
             tiles=[(r, 6) for r in range(7)] + [(6, c) for c in range(5, -1, -1)]),
        # left  turn N→E: south on col 6, pivot (4,6), exit EAST on row 4 (eastbound ✓)
        dict(spawn=(+3.0, -APPROACH_M), vel=(0, +1),
             tiles=[(r, 6) for r in range(5)] + [(4, c) for c in range(7, 10)]),
    ],
    "S": [
        # straight outer / inner
        dict(spawn=(-3.0, +APPROACH_M), vel=(0, -1), tiles=[(r, 3) for r in range(9, -1, -1)]),
        dict(spawn=(-1.0, +APPROACH_M), vel=(0, -1), tiles=[(r, 4) for r in range(9, -1, -1)]),
        # right turn S→E: north on col 3, pivot (3,3), exit EAST on row 3 (eastbound ✓)
        dict(spawn=(-3.0, +APPROACH_M), vel=(0, -1),
             tiles=[(r, 3) for r in range(9, 2, -1)] + [(3, c) for c in range(4, 10)]),
        # left  turn S→W: north on col 3, pivot (5,3), exit WEST on row 5 (westbound ✓)
        dict(spawn=(-3.0, +APPROACH_M), vel=(0, -1),
             tiles=[(r, 3) for r in range(9, 4, -1)] + [(5, c) for c in range(2, -1, -1)]),
    ],
    "E": [
        # straight outer / inner
        dict(spawn=(+APPROACH_M, +3.0), vel=(-1, 0), tiles=[(6, c) for c in range(9, -1, -1)]),
        dict(spawn=(+APPROACH_M, +1.0), vel=(-1, 0), tiles=[(5, c) for c in range(9, -1, -1)]),
        # right turn E→N: west on row 6, pivot (6,4), exit NORTH on col 4 (northbound ✓)
        dict(spawn=(+APPROACH_M, +3.0), vel=(-1, 0),
             tiles=[(6, c) for c in range(9, 3, -1)] + [(r, 4) for r in range(5, -1, -1)]),
        # left  turn E→S: west on row 6, pivot (6,5), exit SOUTH on col 5 (southbound ✓)
        dict(spawn=(+APPROACH_M, +3.0), vel=(-1, 0),
             tiles=[(6, c) for c in range(9, 4, -1)] + [(r, 5) for r in range(7, 10)]),
    ],
    "W": [
        # straight outer / inner
        dict(spawn=(-APPROACH_M, -3.0), vel=(+1, 0), tiles=[(3, c) for c in range(10)]),
        dict(spawn=(-APPROACH_M, -1.0), vel=(+1, 0), tiles=[(4, c) for c in range(10)]),
        # right turn W→S: east on row 3, pivot (3,6), exit SOUTH on col 6 (southbound ✓)
        dict(spawn=(-APPROACH_M, -3.0), vel=(+1, 0),
             tiles=[(3, c) for c in range(7)] + [(r, 6) for r in range(4, 10)]),
        # left  turn W→N: east on row 3, pivot (3,4), exit NORTH on col 4 (northbound ✓)
        dict(spawn=(-APPROACH_M, -3.0), vel=(+1, 0),
             tiles=[(3, c) for c in range(5)] + [(r, 4) for r in range(2, -1, -1)]),
    ],
}


# ---------------------------------------------------------------------------
# Simulation vehicle
# ---------------------------------------------------------------------------
_vid_counter = itertools.count(1)

@dataclass
class SimVehicle:
    vid:       str
    x:         float      # world metres from intersection centre
    y:         float
    dx:        float      # unit velocity vector
    dy:        float
    direction: str
    tiles:     List[Tuple[int,int]]
    color:     Tuple[int,int,int]
    state:     str = "IDLE"
    request_id: Optional[str] = None
    grant: Optional[ReservationGrant] = None
    tile_index: int = 0            # progress through intersection tiles
    # Tick at which each reserved tile becomes this vehicle's, straight from
    # the grant. Crossing is driven from these rather than from a speed, so the
    # space a vehicle occupies is the space it was actually granted.
    tile_ticks: List[int] = field(default_factory=list)
    spawn_tick: int = 0
    # None until the vehicle asks. Tick 0 is a real tick — the first
    # spawn can land on it and request the same tick — so a plain 0
    # default made `if v.request_tick` read "never asked" for a vehicle
    # that had, and it was left out of the completed count and the
    # throughput sparkline for the whole session.
    request_tick: Optional[int] = None
    ticks_since_deny: int = 0
    done: bool = False

    # Derived helpers
    @property
    def dist_to_centre(self) -> float:
        return math.hypot(self.x, self.y)

    @property
    def inside_intersection(self) -> bool:
        half = INTERSECTION_M / 2
        return abs(self.x) <= half and abs(self.y) <= half

    @property
    def metres_to_junction(self) -> float:
        """
        Distance still to travel before entering the junction box.

        Measured along the direction of travel, because that is what
        inside_intersection tests. Distance to the centre is not the same thing:
        a vehicle in an offset lane sits 10.4 m from the centre while already
        inside the box, so a stop line placed on that measure lets it hold
        station in the middle of the junction.
        """
        half = INTERSECTION_M / 2
        along = abs(self.y) if abs(self.dy) > abs(self.dx) else abs(self.x)
        return along - half

    def world_to_screen(self) -> Tuple[int, int]:
        """Convert world (m) → screen pixels."""
        sx = GRID_OX + GRID_PX // 2 + int(self.x * PX_PER_M)
        sy = GRID_OY + GRID_PX // 2 + int(self.y * PX_PER_M)
        return sx, sy


# ---------------------------------------------------------------------------
# Core simulation state
# ---------------------------------------------------------------------------
def _coordinates(topology: NetworkTopology) -> Dict[str, Tuple[float, float]]:
    """Junction id to position, for comparing two readings of the network."""
    return {
        node.intersection_id: (node.world_x, node.world_y)
        for node in topology.nodes.values()
    }


def report_topology_mismatch(
    configured: NetworkTopology, from_sumo: NetworkTopology
) -> bool:
    """
    Say so when the config and the SUMO network describe different layouts.

    They are two hand-maintained copies of one thing: the config's network
    section drives mock runs, sumo/network.net.xml drives live runs and is what
    sumo-gui draws, and nothing keeps them in step. Silently preferring either
    one is the wrong answer — it hides that a run and the picture of it disagree.

    Returns True if a mismatch was reported.
    """
    config_xy, sumo_xy = _coordinates(configured), _coordinates(from_sumo)
    if config_xy == sumo_xy:
        return False

    print("[visualize] The config and the SUMO network disagree about the layout.")
    for junction in sorted(set(config_xy) | set(sumo_xy)):
        here, there = config_xy.get(junction), sumo_xy.get(junction)
        if here != there:
            print(f"[visualize]   {junction}: config {here}, network.net.xml {there}")
    print("[visualize] Showing the config, which is what you edited. Live SUMO runs")
    print("[visualize] read network.net.xml — run ./sumo/build_network.sh to match.")
    return True


def load_network_topology(
    config_path: str = "config/simulation_config.yaml",
) -> NetworkTopology:
    """
    Read the network the rest of the project runs on, not a copy of it.

    The config's network section wins. It is the file a user edits, so an edit
    that does not show up in the window is a bug however defensible the reason:
    preferring network.net.xml meant the section could be changed with no
    visible effect at all.

    The SUMO network is still read when it is there, only to check the two
    agree. They are separate hand-maintained copies of one layout, and a
    disagreement matters — it means a live run and this picture of it are not
    the same network — so it is reported rather than quietly resolved.

    Failure is never fatal. The visualiser is a demonstration, and refusing to
    open because a config file is mid-edit would be a worse outcome than drawing
    the default ring and saying so.
    """
    try:
        config = SimulationConfig.load(config_path)
        configured = (
            MockTopologyLoader(config.network_section).load()
            if config.network_section else None
        )
        from_sumo = (
            make_topology_loader(net_file=config.sumo_net_file).load()
            if os.path.isfile(config.sumo_net_file) else None
        )

        if configured is not None and configured.nodes:
            if from_sumo is not None and from_sumo.nodes:
                report_topology_mismatch(configured, from_sumo)
            return configured
        if from_sumo is not None and from_sumo.nodes:
            return from_sumo
        print("[visualize] Network has no junctions; using the built-in ring.")
    except (ConfigError, OSError, KeyError, ValueError, RuntimeError) as exc:
        # RuntimeError included because SumoNetworkLoader raises it when sumolib
        # is missing — which is exactly the case this fallback exists for, and
        # the one it used to die on: the committed network file is there, so the
        # loader is chosen, and then it cannot read it.
        print(f"[visualize] Could not read the network ({exc.__class__.__name__}); "
              f"using the built-in ring.")
    return MockTopologyLoader().load()


class IntersectionSim:
    def __init__(
        self,
        density: str = "moderate",
        intersection_id: str = DEFAULT_INTERSECTION,
        topology: Optional[NetworkTopology] = None,
    ) -> None:
        # The junction on screen is one of the network's real intersections, not
        # an invented one. Taking its id and coordinates from the same topology
        # the study runs on is what lets the panel say where this junction sits
        # rather than just that it exists.
        self.topology = topology if topology is not None else load_network_topology()
        if intersection_id not in self.topology.nodes:
            known = ", ".join(sorted(self.topology.nodes))
            raise SystemExit(
                f"Unknown intersection '{intersection_id}'. Choose one of: {known}"
            )
        self.intersection_id = intersection_id
        self.node = self.topology.nodes[intersection_id]

        self.grid     = TileGrid(GRID_ROWS, GRID_COLS)
        self.manager  = IntersectionManager(intersection_id, FIFOPolicy())
        self.collector = DataCollector()
        self.density  = density
        self.tick     = 0
        self.vehicles: List[SimVehicle] = []
        self.reserved_tiles: Dict[int, Tuple[int,int,int]] = {}  # tile_id → color
        self._color_cycle = itertools.cycle(VEHICLE_PALETTE)
        self._spawn_accum = 0.0
        self.completed  = 0
        self.peak_vehicles  = 0
        self.peak_tile_occ  = 0
        self._sparkline: List[int] = []
        self._spark_accum   = 0
        self._spark_last    = 0

        # Seeded from the junction id, so each one shows its own traffic while
        # staying reproducible run to run. A single fixed seed made every
        # junction replay byte-identical arrivals, which meant switching
        # between them changed the label and nothing else.
        #
        # Owned rather than global: random.seed(42) reset the interpreter's RNG
        # for the whole process, so anything else drawing from it was silently
        # made deterministic by opening the visualiser.
        self._rng = random.Random(
            zlib.crc32(intersection_id.encode()) if intersection_id else 42
        )

    # ------------------------------------------------------------------
    # ------------------------------------------------------------------
    def step(self) -> None:
        """Advance simulation by one tick."""
        self._try_spawn()
        self._update_vehicles()
        self.manager.tick(self.tick)
        self._refresh_reserved_tiles()
        self.tick += 1
        self.peak_vehicles = max(self.peak_vehicles, len(self.vehicles))
        self.peak_tile_occ = max(self.peak_tile_occ, len(self.reserved_tiles))
        if (self.tick - self._spark_last) >= SPARKLINE_WINDOW:
            self._sparkline.append(self._spark_accum)
            if len(self._sparkline) > SPARKLINE_BARS:
                self._sparkline.pop(0)
            self._spark_accum = 0
            self._spark_last = self.tick

    # ------------------------------------------------------------------
    def _try_spawn(self) -> None:
        rate = DENSITY_RATES.get(self.density, DENSITY_RATES["moderate"])
        self._spawn_accum += rate
        while self._spawn_accum >= 1.0:
            self._spawn_accum -= 1.0
            direction = self._rng.choice(list(LANE_DEFS.keys()))
            defn = self._rng.choice(LANE_DEFS[direction])
            sx, sy = defn["spawn"]
            v = SimVehicle(
                vid=f"V{next(_vid_counter):04d}",
                x=sx, y=sy,
                dx=float(defn["vel"][0]),
                dy=float(defn["vel"][1]),
                direction=direction,
                tiles=list(defn["tiles"]),
                color=next(self._color_cycle),
                spawn_tick=self.tick,
            )
            self.vehicles.append(v)

    # ------------------------------------------------------------------
    def _update_vehicles(self) -> None:
        keep = []
        for v in self.vehicles:
            self._tick_vehicle(v)
            if not v.done:
                keep.append(v)
            elif v.state == "CLEARING" and v.request_tick is not None:
                self.completed += 1
                self._spark_accum += 1
        self.vehicles = keep

    # ------------------------------------------------------------------
    def _get_leading_gap(self, v: SimVehicle) -> float:
        """Gap in metres to the nearest vehicle ahead in the same lane. Returns inf if none."""
        my_prog = v.x * v.dx + v.y * v.dy
        min_gap = float("inf")
        for other in self.vehicles:
            if other is v or other.direction != v.direction:
                continue
            # Same lane: lateral alignment (x for N/S, y for E/W)
            if v.dx == 0:
                if abs(other.x - v.x) > 1.2:
                    continue
            else:
                if abs(other.y - v.y) > 1.2:
                    continue
            other_prog = other.x * v.dx + other.y * v.dy
            gap = other_prog - my_prog - VEHICLE_LEN_M
            if 0 < gap < min_gap:
                min_gap = gap
        return min_gap

    def _follow_factor(self, v: SimVehicle) -> float:
        """Speed multiplier [0,1] based on gap to vehicle ahead."""
        gap = self._get_leading_gap(v)
        if gap <= MIN_FOLLOW_M:
            return 0.0
        if gap < SLOW_FOLLOW_M:
            return (gap - MIN_FOLLOW_M) / (SLOW_FOLLOW_M - MIN_FOLLOW_M)
        return 1.0

    def _tick_vehicle(self, v: SimVehicle) -> None:
        half = INTERSECTION_M / 2

        if v.state == "IDLE":
            sf = self._follow_factor(v)
            v.x += v.dx * VEHICLE_SPEED_MS * sf * TICK_DURATION
            v.y += v.dy * VEHICLE_SPEED_MS * sf * TICK_DURATION
            if v.dist_to_centre < APPROACH_M * 0.6 and not v.request_id:
                self._send_request(v)

        elif v.state == "DENIED":
            # Decelerate and hold short of the junction until the retry window
            # opens, then re-request. Deleting the vehicle instead would make
            # traffic evaporate mid-road at exactly the densities the panel is
            # meant to illustrate, and would leave the wait and throughput
            # figures counting only vehicles that were never refused.
            v.ticks_since_deny += 1
            if v.dist_to_centre > half + 2.0:
                sf = self._follow_factor(v)
                v.x += v.dx * VEHICLE_SPEED_MS * 0.25 * sf * TICK_DURATION
                v.y += v.dy * VEHICLE_SPEED_MS * 0.25 * sf * TICK_DURATION
            if v.ticks_since_deny >= DENY_RETRY_TICKS:
                v.ticks_since_deny = 0
                v.state = "IDLE"
            return

        elif v.state == "GRANTED":
            # A window that has closed is no longer permission to cross. The
            # queue ahead can hold a granted vehicle past its last reserved
            # tick — _follow_factor stops it dead within MIN_FOLLOW_M, and a
            # refused turner shares its lane — and without this it carried on
            # into the box on a reservation manager.tick had already expired,
            # possibly into tiles since granted to somebody else. VehicleAgent
            # has _check_late_arrival for exactly this; the visualiser had
            # nothing, and its own _place_on_schedule docstring claims two
            # vehicles cannot be drawn overlapping.
            if (
                v.tile_ticks
                and self.tick > v.tile_ticks[-1]
                and not v.inside_intersection
            ):
                self.manager.on_vehicle_cleared(v.vid)
                v.grant = None
                v.tile_ticks = []
                # The request id goes too. The IDLE branch only asks when it is
                # unset, so leaving it made the vehicle a ghost: it could never
                # request again and drove on through the junction holding
                # nothing at all.
                v.request_id = None
                v.state = "DENIED"
                v.ticks_since_deny = 0
                return

            # Approach, but do not cross the stop line before the tick the
            # first tile was reserved for. Entering early is what made two
            # vehicles meet inside the junction: both held a reservation on the
            # tile, at different timesteps, and arrived at the same one.
            entry_tick = v.tile_ticks[0] if v.tile_ticks else self.tick
            early = self.tick < entry_tick
            # One step is all it takes to cross the line, so the vehicle is held
            # as soon as the next step would put it inside.
            at_line = v.metres_to_junction <= VEHICLE_SPEED_MS * TICK_DURATION
            if not (early and at_line):
                # A grant is permission to cross the junction, not permission to
                # drive through the queue in front of it. Approaching at full
                # speed regardless of the gap ahead put granted vehicles through
                # the vehicles waiting on their own arm.
                sf = self._follow_factor(v)
                v.x += v.dx * VEHICLE_SPEED_MS * sf * TICK_DURATION
                v.y += v.dy * VEHICLE_SPEED_MS * sf * TICK_DURATION
            # Crossing begins when the window opens, not merely when the vehicle
            # is inside the box. Without the second test a vehicle held at the
            # line flipped to CLEARING anyway and _place_on_schedule parked it on
            # its first reserved tile before that tile was its.
            if v.inside_intersection and self.tick >= entry_tick:
                v.state = "CLEARING"
                v.tile_index = 0

        elif v.state == "CLEARING":
            step = VEHICLE_SPEED_MS * TICK_DURATION
            placed = self._place_on_schedule(v)
            if not placed:
                # Past the last reserved tile — carry on in the last heading
                # until off-grid.
                v.x += v.dx * step
                v.y += v.dy * step
            # Exit check
            if not v.inside_intersection and (
                abs(v.x) > half + 1 or abs(v.y) > half + 1
            ):
                # One call. handle_cancel and on_vehicle_cleared both route to
                # IntersectionManager._release_vehicle, so cancelling first made
                # the clearance a guaranteed no-op — and the ReservationCancel
                # built to reach it was observed by nothing, since this
                # collector is fed only notify_request/grant/deny. Clearing is
                # what actually happened here, so that is what is reported.
                self.manager.on_vehicle_cleared(v.vid)
                v.done = True
                return
            if abs(v.x) > APPROACH_M * 1.2 or abs(v.y) > APPROACH_M * 1.2:
                v.done = True

        # Remove if gone off-screen and never got a grant
        if abs(v.x) > APPROACH_M * 1.3 or abs(v.y) > APPROACH_M * 1.3:
            v.done = True

    # ------------------------------------------------------------------
    def _send_request(self, v: SimVehicle) -> None:
        tiles  = v.tiles
        travel_ticks = int(v.dist_to_centre / (VEHICLE_SPEED_MS * TICK_DURATION))
        arrival_tick  = self.tick + travel_ticks

        # A tile is reserved for every tick the vehicle is in it, plus one for
        # the transition into the next. Reserving a single instant per tile —
        # which is what this did — left the table technically exclusive and
        # practically useless: a vehicle occupies a tile for TICKS_PER_TILE
        # ticks, so two vehicles could hold the same tile one tick apart, both
        # be perfectly on schedule, and still be inside it together.
        # When each tile becomes this vehicle's. Computed here and handed to
        # the vehicle on grant, rather than recovered from the reservation by
        # assuming a fixed number of entries per tile — an assumption the
        # longer final window already broke once.
        schedule = [arrival_tick + i * TICKS_PER_TILE for i in range(len(tiles))]

        trajectory = []
        for i, (row, col) in enumerate(tiles):
            # The last tile is held longer. Past its schedule a vehicle keeps
            # rolling until it is off the grid, holding nothing, and could clip
            # the exit tile just as another vehicle's schedule brought it in.
            # Every clash that survived the per-tick windows was this one.
            dwell = TICKS_PER_TILE * (2 if i == len(tiles) - 1 else 1)
            trajectory.extend(
                TileTimePair(
                    tile_id=self.grid.tile_id(row, col),
                    timestep=arrival_tick + i * TICKS_PER_TILE + offset,
                )
                for offset in range(dwell + 1)
            )

        req = ReservationRequest(
            vehicle_id=v.vid,
            length=4.5, width=2.0,
            arrival_time=float(arrival_tick) * TICK_DURATION,
            speed=VEHICLE_SPEED_MS,
            trajectory=trajectory,
        )

        v.request_tick = self.tick
        # Seconds, not ticks. DataCollector measures a wait by subtracting one
        # of these from another and ScenarioMetrics reports it in seconds, so
        # feeding it tick indices made the panel's 'Mean wait' twenty times too
        # large. The same call used to mix the two: req.arrival_time is in
        # seconds while current_time was a tick count, so the policy's retry
        # window came out one tick wide instead of one second.
        now = self.tick * TICK_DURATION
        self.collector.notify_request(req.vehicle_id, now)
        result = self.manager.handle_request(req, now)

        if isinstance(result, ReservationGrant):
            v.state      = "GRANTED"
            v.grant      = result
            v.request_id = result.request_id
            v.tile_ticks = schedule
            self.collector.notify_grant(result, now)
        else:
            v.state           = "DENIED"
            v.ticks_since_deny = 0
            self.collector.notify_deny(result, now)

    # ------------------------------------------------------------------
    def _place_on_schedule(self, v: SimVehicle) -> bool:
        """
        Put a crossing vehicle where its grant says it should be, this tick.

        The reservation is a set of tile-and-timestep pairs, and the table
        guarantees no two vehicles hold the same pair. Driving the crossing from
        those timesteps is what carries that guarantee onto the screen: before,
        the vehicle moved at a constant speed towards each tile in turn, so two
        vehicles holding the same tile at *different* timesteps could reach it
        on the same tick and be drawn on top of each other. The protocol had not
        failed; the picture simply was not showing what it had decided.

        Returns False once the schedule is exhausted.
        """
        ticks, tiles = v.tile_ticks, v.tiles
        if not ticks or self.tick >= ticks[-1]:
            return False

        centre = lambda i: (float(tiles[i][1] * 2 - 9), float(tiles[i][0] * 2 - 9))

        index = 0
        for i in range(len(ticks) - 1):
            if ticks[i] <= self.tick < ticks[i + 1]:
                index = i
                break
        else:
            index = 0 if self.tick < ticks[0] else len(ticks) - 1

        v.tile_index = index
        x0, y0 = centre(index)
        if index + 1 < len(tiles):
            x1, y1 = centre(index + 1)
            span = max(1, ticks[index + 1] - ticks[index])
            frac = min(1.0, max(0.0, (self.tick - ticks[index]) / span))
            v.x, v.y = x0 + (x1 - x0) * frac, y0 + (y1 - y0) * frac
            heading = math.hypot(x1 - x0, y1 - y0)
            if heading > 0:
                v.dx, v.dy = (x1 - x0) / heading, (y1 - y0) / heading
        else:
            v.x, v.y = x0, y0
        return True

    # ------------------------------------------------------------------
    def _refresh_reserved_tiles(self) -> None:
        self.reserved_tiles = {}
        for v in self.vehicles:
            if v.grant and v.state in ("GRANTED", "CLEARING"):
                for pair in v.grant.reserved_tiles:
                    if pair.timestep >= self.tick:
                        self.reserved_tiles[pair.tile_id] = v.color

    # ------------------------------------------------------------------
    @property
    def avg_wait(self) -> float:
        """
        Mean wait, measured by the project's own DataCollector.

        The panel used to keep a second accumulator timed from v.request_tick,
        which _send_request overwrites on every retry — so it measured from the
        last attempt and threw away the refusal time, which is the part of the
        wait worth showing. A request and its answer resolve within one tick, so
        a vehicle refused five times reported the wait of its sixth request.

        The collector times from the first request of an approach and is already
        fed by this simulation, so there was never a reason to compute it twice.
        """
        waits = [g.wait_time for g in self.collector.grants]
        return sum(waits) / len(waits) if waits else 0.0

    @property
    def denial_rate(self) -> float:
        return self.manager.denial_rate

    @property
    def state_counts(self) -> Dict[str, int]:
        counts: Dict[str, int] = {s: 0 for s in STATE_COLORS}
        for v in self.vehicles:
            if v.state in counts:
                counts[v.state] += 1
        return counts

    @property
    def direction_counts(self) -> Dict[str, int]:
        counts = {"N": 0, "S": 0, "E": 0, "W": 0}
        for v in self.vehicles:
            counts[v.direction] += 1
        return counts

    @property
    def direction_queued(self) -> Dict[str, int]:
        """
        Vehicles per approach that are waiting on the junction.

        Waiting means DENIED: the manager answers within the tick the request is
        made, so a vehicle is never observably mid-request. Counting a pending
        state instead left every approach reading zero.
        """
        counts = {"N": 0, "S": 0, "E": 0, "W": 0}
        for v in self.vehicles:
            if v.state == "DENIED":
                counts[v.direction] += 1
        return counts


# ---------------------------------------------------------------------------
# Renderer
# ---------------------------------------------------------------------------
class Renderer:
    def __init__(self, screen: pygame.Surface, font_sm, font_md, font_lg) -> None:
        self.screen  = screen
        self.font_sm = font_sm
        self.font_md = font_md
        self.font_lg = font_lg

    # ------------------------------------------------------------------
    def draw(self, sim: IntersectionSim, speed: float, paused: bool) -> None:
        self.screen.fill(C_BG)
        self._draw_roads()
        self._draw_tiles(sim)
        self._draw_direction_badges(sim)
        self._draw_junction_label(sim)
        self._draw_vehicles(sim)
        self._draw_stats(sim, speed, paused)
        self._draw_divider()
        pygame.display.flip()

    # ------------------------------------------------------------------
    def _draw_junction_label(self, sim: IntersectionSim) -> None:
        """
        Name the junction and give its position, as a card over the view.

        Without it the view is anonymous: four identical arms that could be any
        intersection in the network. The id ties what is on screen to the
        manager in the panel and to the ids in the results, and the coordinates
        say which corner of the ring this is.

        Drawn in the top-left quadrant, which the roads never cross. Centred on
        the junction it collided with the traffic it was labelling — vehicles
        draw last, so they simply covered it.
        """
        s = self.screen
        title = self.font_md.render(sim.intersection_id, True, C_MAP_ACTIVE)
        coords = self.font_sm.render(
            f"({sim.node.world_x:.0f}, {sim.node.world_y:.0f}) m",
            True, C_TEXT_MUTED,
        )

        pad = 8
        card = pygame.Rect(
            12, 12,
            max(title.get_width(), coords.get_width()) + pad * 2,
            title.get_height() + coords.get_height() + pad * 2 + 2,
        )
        pygame.draw.rect(s, C_PANEL, card, border_radius=4)
        s.blit(title, (card.left + pad, card.top + pad))
        s.blit(coords, (card.left + pad, card.top + pad + title.get_height() + 2))

    # ------------------------------------------------------------------
    def _draw_roads(self) -> None:
        s = self.screen
        # Horizontal road (E–W)
        road_h = pygame.Rect(0, GRID_OY + TILE_PX * 3, SIM_W, TILE_PX * 4)
        pygame.draw.rect(s, C_ROAD, road_h)
        # Vertical road (N–S)
        road_v = pygame.Rect(GRID_OX + TILE_PX * 3, 0, TILE_PX * 4, WIN_H)
        pygame.draw.rect(s, C_ROAD, road_v)

        int_x0 = GRID_OX + TILE_PX * 3
        int_x1 = GRID_OX + TILE_PX * 7
        int_y0 = GRID_OY + TILE_PX * 3
        int_y1 = GRID_OY + TILE_PX * 7

        def h_dashes(py: int, color, step: int = 24, dash: int = 14) -> None:
            for x in range(0, SIM_W, step):
                r = pygame.Rect(x, py, dash, 2)
                if r.right > int_x0 and r.left < int_x1:
                    continue
                pygame.draw.rect(s, color, r)

        def v_dashes(px: int, color, step: int = 24, dash: int = 14) -> None:
            for y in range(0, WIN_H, step):
                r = pygame.Rect(px, y, 2, dash)
                if r.bottom > int_y0 and r.top < int_y1:
                    continue
                pygame.draw.rect(s, color, r)

        # Centre lines (opposing lanes) — solid-ish dashes
        h_dashes(GRID_OY + TILE_PX * 5 - 1, C_DIVIDER)
        v_dashes(GRID_OX + TILE_PX * 5 - 1, C_DIVIDER)

        # Same-direction lane dividers — sparser, subtler
        h_dashes(GRID_OY + TILE_PX * 4 - 1, C_LANE_MARK, step=32, dash=10)
        h_dashes(GRID_OY + TILE_PX * 6 - 1, C_LANE_MARK, step=32, dash=10)
        v_dashes(GRID_OX + TILE_PX * 4 - 1, C_LANE_MARK, step=32, dash=10)
        v_dashes(GRID_OX + TILE_PX * 6 - 1, C_LANE_MARK, step=32, dash=10)

        # Stop lines at each road entry into the intersection grid
        pygame.draw.line(s, C_STOP_LINE, (int_x0, int_y0), (int_x1, int_y0), 2)  # N entry
        pygame.draw.line(s, C_STOP_LINE, (int_x0, int_y1), (int_x1, int_y1), 2)  # S entry
        pygame.draw.line(s, C_STOP_LINE, (int_x0, int_y0), (int_x0, int_y1), 2)  # W entry
        pygame.draw.line(s, C_STOP_LINE, (int_x1, int_y0), (int_x1, int_y1), 2)  # E entry

    # ------------------------------------------------------------------
    def _draw_tiles(self, sim: IntersectionSim) -> None:
        s = self.screen
        for row in range(GRID_ROWS):
            for col in range(GRID_COLS):
                on_ns = 3 <= col <= 6
                on_ew = 3 <= row <= 6
                if not (on_ns or on_ew):
                    continue  # corner — outside road, don't draw
                tid = sim.grid.tile_id(row, col)
                rx  = GRID_OX + col * TILE_PX
                ry  = GRID_OY + row * TILE_PX
                rect = pygame.Rect(rx, ry, TILE_PX - 1, TILE_PX - 1)
                if tid in sim.reserved_tiles:
                    color = sim.reserved_tiles[tid]
                    fill = tuple(min(255, int(c * 0.65)) for c in color)
                    pygame.draw.rect(s, fill, rect)
                    pygame.draw.rect(s, color, rect, 1)
                else:
                    base = C_TILE_FREE if (on_ns and on_ew) else C_TILE_APPROACH
                    pygame.draw.rect(s, base, rect)
                    pygame.draw.rect(s, C_GRID_LINE, rect, 1)

    # ------------------------------------------------------------------
    def _draw_vehicles(self, sim: IntersectionSim) -> None:
        s = self.screen
        for v in sim.vehicles:
            sx, sy = v.world_to_screen()
            # Clamp to sim panel
            if sx < 4 or sx > SIM_W - 4 or sy < 4 or sy > WIN_H - 4:
                continue

            state_color = STATE_COLORS.get(v.state, (180, 180, 180))
            angle = math.degrees(math.atan2(-v.dy, v.dx))

            # Draw vehicle body (rotated rectangle via polygon)
            w, h = 22, 12
            corners = [(-w/2, -h/2), (w/2, -h/2), (w/2, h/2), (-w/2, h/2)]
            rad = math.radians(-angle)
            cos_a, sin_a = math.cos(rad), math.sin(rad)
            pts = [
                (sx + x*cos_a - y*sin_a, sy + x*sin_a + y*cos_a)
                for x, y in corners
            ]
            pygame.draw.polygon(s, v.color, pts)
            pygame.draw.polygon(s, state_color, pts, 2)

            # Direction arrow — length reflects current speed state
            arrow_len = {"IDLE": 14, "GRANTED": 14, "CLEARING": 14,
                         "DENIED": 0}.get(v.state, 12)
            ax = sx + math.cos(math.radians(angle)) * arrow_len
            ay = sy - math.sin(math.radians(angle)) * arrow_len
            pygame.draw.line(s, state_color, (sx, sy), (int(ax), int(ay)), 2)

            # State dot above vehicle
            dot_x = sx
            dot_y = sy - 18
            pygame.draw.circle(s, state_color, (dot_x, dot_y), 4)

            # Vehicle ID (tiny)
            lbl = self.font_sm.render(v.vid[-4:], True, C_TEXT_MUTED)
            s.blit(lbl, (dot_x - lbl.get_width()//2, dot_y - 14))

    # ------------------------------------------------------------------
    def _draw_direction_badges(self, sim: IntersectionSim) -> None:
        """Draw per-direction vehicle count badges at each road entry."""
        s = self.screen
        total  = sim.direction_counts
        queued = sim.direction_queued

        # Badge anchors: centred on each road mouth, just outside the grid
        cx = GRID_OX + TILE_PX * 5   # centre of N-S road (between cols 5 & 6)
        cy = GRID_OY + TILE_PX * 5   # centre of E-W road (between rows 5 & 6)
        anchors = {
            "N": (cx,          GRID_OY - 20),
            "S": (cx,          GRID_OY + GRID_PX + 8),
            "E": (GRID_OX + GRID_PX + 8,  cy),
            "W": (GRID_OX - 8, cy),
        }
        # Text aligns: N/S centred, E left-anchored, W right-anchored
        for dirn, (bx, by) in anchors.items():
            t  = total[dirn]
            q  = queued[dirn]
            fg = C_WAITING if q > 0 else C_TEXT_MUTED
            label = f"{dirn}:{t}" if q == 0 else f"{dirn}:{t} ({q}q)"
            surf = self.font_sm.render(label, True, fg)
            if dirn == "W":
                s.blit(surf, (bx - surf.get_width(), by - surf.get_height() // 2))
            elif dirn in ("N", "S"):
                s.blit(surf, (bx - surf.get_width() // 2, by))
            else:
                s.blit(surf, (bx, by - surf.get_height() // 2))

    # ------------------------------------------------------------------
    def _draw_stats(self, sim: IntersectionSim, speed: float, paused: bool) -> int:
        """Draw the side panel. Returns the y it finished at, so a test can
        assert the whole panel fits inside the window — the controls legend is
        last, and once it ran off the bottom nobody could discover the keys."""
        s  = self.screen
        sx = STATS_X
        y  = 20

        def line(text: str, color=C_TEXT, font=None, indent=0) -> None:
            nonlocal y
            f = font or self.font_md
            surf = f.render(text, True, color)
            s.blit(surf, (sx + indent, y))
            y += surf.get_height() + 4

        def gap(n=8) -> None:
            nonlocal y; y += n

        def hrule() -> None:
            nonlocal y
            pygame.draw.line(s, C_DIVIDER, (sx, y), (sx + STATS_W, y), 1)
            y += 10

        # Title
        line("AIM Visualizer", font=self.font_lg)
        hrule()

        # Sim status
        # ASCII "x" and %g: the panel font has no multiplication sign, and
        # rounding to whole numbers printed every half-step wrongly - 0.5x as
        # "x0", and both 1.5x and 2.5x as "x2" - while the startup banner
        # printed the same value correctly, so the two disagreed on screen.
        status = "PAUSED" if paused else f"x{speed:g} speed"
        line(f"Tick   {sim.tick:>6}", C_TEXT_MUTED)
        line(f"Status {status}", STATE_COLORS["GRANTED"] if not paused else STATE_COLORS["DENIED"])
        line("Policy FIFO", C_TEXT_MUTED)
        line(f"Density {sim.density.upper()}", C_TEXT_MUTED)
        hrule()

        # Network position
        line("Network position", font=self.font_md)
        gap(4)
        line(
            f"{sim.intersection_id} at "
            f"({sim.node.world_x:.0f}, {sim.node.world_y:.0f}) m",
            C_MAP_ACTIVE, indent=8,
        )
        # Adjacent junctions are not listed: the map draws the links, and the
        # panel has no room to say twice what it already shows.
        y = self._draw_minimap(sim, sx, y)
        hrule()

        # Protocol counters
        line("Protocol", font=self.font_md)
        gap(4)
        line(f"Grants    {sim.manager.grant_count:>5}", STATE_COLORS["GRANTED"], indent=8)
        line(f"Denials   {sim.manager.deny_count:>5}", STATE_COLORS["DENIED"], indent=8)
        pct = int(sim.denial_rate * 100)
        bar_w = int((STATS_W - 16) * sim.denial_rate)
        bar_rect = pygame.Rect(sx + 8, y, bar_w, 6)
        bg_rect  = pygame.Rect(sx + 8, y, STATS_W - 16, 6)
        pygame.draw.rect(s, C_TILE_FREE, bg_rect, border_radius=3)
        if bar_w > 0:
            col = (
                STATE_COLORS["GRANTED"] if pct < 20
                else C_WAITING if pct < 40
                else STATE_COLORS["DENIED"]
            )
            pygame.draw.rect(s, col, bar_rect, border_radius=3)
        y += 14
        line(f"Denial rate {pct}%", C_TEXT_MUTED, indent=8)
        hrule()

        # Wait time
        line("Wait time", font=self.font_md)
        gap(4)
        line(f"Mean  {sim.avg_wait:.2f}s", C_TEXT, indent=8)
        line(f"Trips {sim.completed:>5}", C_TEXT_MUTED, indent=8)
        hrule()

        # Throughput sparkline
        line("Throughput", font=self.font_md)
        gap(4)
        bars = sim._sparkline
        chart_w = STATS_W - 16
        chart_h = 28
        bg_sp = pygame.Rect(sx + 8, y, chart_w, chart_h)
        pygame.draw.rect(s, C_TILE_FREE, bg_sp, border_radius=2)
        if bars:
            max_val = max(bars) or 1
            bw = max(1, chart_w // SPARKLINE_BARS)
            clr = STATE_COLORS["CLEARING"]
            for i, val in enumerate(bars):
                bh = int(chart_h * val / max_val)
                if bh > 0:
                    t = val / max_val
                    rc = tuple(int(clr[j] * t + C_TILE_FREE[j] * (1 - t)) for j in range(3))
                    pygame.draw.rect(s, rc, pygame.Rect(sx + 8 + i * bw, y + chart_h - bh, bw - 1, bh))
            rate = bars[-1] / (SPARKLINE_WINDOW * TICK_DURATION)
            y += chart_h + 4
            line(f"{rate:.1f} veh/s (last window)", C_TEXT_MUTED, font=self.font_sm, indent=8)
        else:
            y += chart_h + 4
            line("warming up...", C_TEXT_MUTED, font=self.font_sm, indent=8)
        hrule()

        # Vehicle states
        line("Active vehicles", font=self.font_md)
        gap(4)
        counts = sim.state_counts
        total_active = sum(counts.values())
        line(f"Total     {total_active:>3}  (peak {sim.peak_vehicles})", C_TEXT, indent=8)
        for state, count in counts.items():
            if count:
                line(f"{state:<12}{count:>3}", STATE_COLORS[state], indent=8)
        gap(4)
        # Direction breakdown — N/S/E/W on one row
        dcnt = sim.direction_counts
        dsurf = self.font_sm.render(
            f"N:{dcnt['N']:>3}  S:{dcnt['S']:>3}  E:{dcnt['E']:>3}  W:{dcnt['W']:>3}",
            True, C_TEXT_MUTED,
        )
        s.blit(dsurf, (sx + 8, y))
        y += dsurf.get_height() + 4
        hrule()

        # Tile occupancy
        occupied = len(sim.reserved_tiles)
        total_tiles = 64  # 10×10 grid minus 4 off-road corners of 3×3 = 100 - 4*9 = 64
        occ_pct = occupied / total_tiles
        line("Tile occupancy", font=self.font_md)
        gap(4)
        bar_w2 = int((STATS_W - 16) * occ_pct)
        bg2 = pygame.Rect(sx + 8, y, STATS_W - 16, 8)
        fg2 = pygame.Rect(sx + 8, y, bar_w2, 8)
        pygame.draw.rect(s, C_TILE_FREE, bg2, border_radius=4)
        if bar_w2 > 0:
            pygame.draw.rect(s, STATE_COLORS["CLEARING"], fg2, border_radius=4)
        y += 16
        line(f"{occupied}/{total_tiles} ({int(occ_pct*100)}%)  peak {sim.peak_tile_occ}", C_TEXT_MUTED, indent=8)
        hrule()

        # Legend — 2 per row to save space
        line("States", font=self.font_md)
        gap(4)
        items = list(STATE_COLORS.items())
        col_w = (STATS_W - 8) // 2
        for i in range(0, len(items), 2):
            for j in range(2):
                if i + j >= len(items):
                    break
                state, color = items[i + j]
                ox = sx + 4 + j * col_w
                pygame.draw.circle(s, color, (ox + 5, y + 6), 4)
                lbl = self.font_sm.render(state, True, C_TEXT_MUTED)
                s.blit(lbl, (ox + 13, y))
            y += self.font_sm.get_height() + 4
        hrule()

        # Controls — compact two-column layout
        line("Controls", C_TEXT_MUTED, font=self.font_sm)
        ctrl = control_legend(len(sim.topology.nodes))
        col_w2 = (STATS_W - 8) // 2
        for i in range(0, len(ctrl), 2):
            for j in range(2):
                if i + j >= len(ctrl):
                    break
                key, desc = ctrl[i + j]
                ox = sx + 8 + j * col_w2
                lbl = self.font_sm.render(f"{key} {desc}", True, C_TEXT_MUTED)
                s.blit(lbl, (ox, y))
            y += self.font_sm.get_height() + 3

        return y

    # ------------------------------------------------------------------
    def _draw_minimap(self, sim: IntersectionSim, sx: int, y: int) -> int:
        """
        Draw the whole network with the junction on screen picked out.

        The main view is one junction filling the window, which says nothing
        about where it sits. This is the answer to "where am I": every
        intersection at its real coordinates, the links between them, and the
        active one highlighted and labelled. Returns the y to carry on drawing
        from.

        Coordinates are scaled to fit whatever the topology happens to be, so a
        network that is not the shipped ring still draws correctly.
        """
        nodes = list(sim.topology.nodes.values())
        if not nodes:
            return y

        box = pygame.Rect(sx + 8, y + 2, STATS_W - 16, 78)
        pygame.draw.rect(self.screen, C_PANEL, box, border_radius=4)

        xs = [n.world_x for n in nodes]
        ys = [n.world_y for n in nodes]
        span_x = max(xs) - min(xs) or 1.0
        span_y = max(ys) - min(ys) or 1.0
        pad = 16

        def to_screen(node) -> Tuple[int, int]:
            # World y grows north; screen y grows down, so it is flipped.
            fx = (node.world_x - min(xs)) / span_x
            fy = (node.world_y - min(ys)) / span_y
            return (
                int(box.left + pad + fx * (box.width - 2 * pad)),
                int(box.bottom - pad - fy * (box.height - 2 * pad)),
            )

        for node in nodes:
            for neighbour_id in sim.topology.neighbours(node.intersection_id):
                neighbour = sim.topology.nodes.get(neighbour_id)
                if neighbour is not None:
                    pygame.draw.line(
                        self.screen, C_MAP_ROAD,
                        to_screen(node), to_screen(neighbour), 2,
                    )

        for node in nodes:
            active = node.intersection_id == sim.intersection_id
            px, py = to_screen(node)
            if active:
                # A ring around the active node, so it reads at a glance.
                pygame.draw.circle(self.screen, C_MAP_ACTIVE, (px, py), 9, 2)
            pygame.draw.circle(
                self.screen, C_MAP_ACTIVE if active else C_MAP_NODE, (px, py), 5
            )
            tag = self.font_sm.render(
                node.intersection_id.replace("INT_", ""), True,
                C_TEXT if active else C_TEXT_MUTED,
            )
            self.screen.blit(tag, (px + 11, py - tag.get_height() // 2))

        return box.bottom + 6

    # ------------------------------------------------------------------
    def _draw_divider(self) -> None:
        pygame.draw.line(self.screen, C_DIVIDER, (SIM_W, 0), (SIM_W, WIN_H), 1)


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
def steps_this_frame(budget: float, speed: float) -> Tuple[int, float]:
    """
    How many simulation steps to run this frame, and the budget to carry over.

    The fractional remainder has to survive between frames or speeds below 1x
    round away to nothing: truncating per frame made every speed under 1.0
    behave exactly like 1.0, and the slow-motion control did nothing.

    Lives here, called by both main() and its tests, because a test that
    reimplements this arithmetic passes whatever main() actually does — which is
    precisely how the original defect went unnoticed.
    """
    budget += clamp_speed(speed)
    steps = int(budget)
    return steps, budget - steps


def next_intersection(current: str, known: List[str], step: int = 1) -> str:
    """
    The intersection `step` places along from `current`, wrapping around.

    Ordered by id so the cycle is the same every run and matches the mini-map
    labels. An unknown current id falls back to the first, which keeps the key
    working rather than raising in the event loop.
    """
    ordered = sorted(known)
    if current not in ordered:
        return ordered[0]
    return ordered[(ordered.index(current) + step) % len(ordered)]


@dataclass
class ViewState:
    """
    Everything a keypress can change. Passed to handle_key so the event
    handling is a function of its inputs rather than a block of rebinding
    buried in an infinite loop — which is the only way it can be tested at all.
    """
    sim: "IntersectionSim"
    speed: float
    paused: bool
    density: str
    quit: bool = False


def handle_key(key: int, view: ViewState) -> ViewState:
    """
    Apply one keypress. Returns the state to carry into the next frame.

    The junction keys rebuild the simulation on the junction they select and
    hand it the topology already loaded. Re-reading the network here would
    re-parse network.net.xml inside the event loop, which stalls the window for
    as long as the parse takes, on every press.
    """
    junctions = sorted(view.sim.topology.nodes)

    if key in (K_QUIT, K_ESCAPE):
        view.quit = True
    elif key == K_PAUSE:
        view.paused = not view.paused
    elif key == K_RESET:
        view.sim = _sim_on(view, view.sim.intersection_id)
    elif key in K_NEXT_JUNCTION:
        view.sim = _sim_on(
            view, next_intersection(view.sim.intersection_id, junctions)
        )
    elif key in K_PREV_JUNCTION:
        view.sim = _sim_on(
            view, next_intersection(view.sim.intersection_id, junctions, step=-1)
        )
    elif key in NUMBER_KEYS or key in KEYPAD_NUMBERS:
        index = (
            NUMBER_KEYS.index(key) if key in NUMBER_KEYS
            else KEYPAD_NUMBERS.index(key)
        )
        if index < len(junctions):
            view.sim = _sim_on(view, junctions[index])
    elif key in K_FASTER:
        view.speed = clamp_speed(view.speed + SPEED_STEP)
    elif key in K_SLOWER:
        view.speed = clamp_speed(view.speed - SPEED_STEP)
    return view


def pump_events(view: ViewState) -> ViewState:
    """
    Drain pygame's event queue into the view state.

    Separated from the frame loop so a test can post a real KEYDOWN and check
    it arrives. Testing handle_key alone proves the bindings are right and
    proves nothing about whether a keypress ever reaches them, which is the
    half that a user actually notices.
    """
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            view.quit = True
        elif event.type == pygame.KEYDOWN:
            view = handle_key(event.key, view)
    return view


def _sim_on(view: ViewState, intersection_id: str) -> "IntersectionSim":
    """Restart the simulation on a junction, reusing the loaded network."""
    return IntersectionSim(
        density=view.density,
        intersection_id=intersection_id,
        topology=view.sim.topology,
    )


def clamp_speed(speed: float) -> float:
    """
    Hold a speed inside the range the UP and DOWN keys enforce.

    --speed took any number. Zero froze the display with no way to recover, and
    a negative one drove the carried budget so far down that UP could not lift
    it back for minutes — the window kept drawing, so it read as a hang rather
    than as bad input.
    """
    return min(max(speed, MIN_SPEED), MAX_SPEED)


def _wrapped_controls(junction_count: int, width: int = BANNER_WIDTH) -> List[str]:
    """
    Lay the shared control legend out in lines no wider than `width`.

    Wrapped rather than joined into one line: the banner draws a box around its
    longest line, and a single run of every binding stretched it half again as
    wide as the text it framed.
    """
    lines: List[str] = []
    current = ""
    for key, what in control_legend(junction_count):
        entry = f"{key} {what}"
        candidate = f"{current}   {entry}" if current else entry
        if len(candidate) > width and current:
            lines.append(current)
            current = entry
        else:
            current = candidate
    if current:
        lines.append(current)
    return lines


def print_welcome(sim: IntersectionSim, speed: float) -> None:
    """
    Say what is about to open, before the window steals the focus.

    A window appearing with no explanation leaves the viewer to infer what they
    are looking at and which keys do anything. This is the one moment they are
    still looking at the terminal, so it is where the orientation belongs.
    """
    real_rate = DENSITY_RATES[sim.density] / TICK_DURATION * 3600 / DEMO_DEMAND_MULTIPLIER
    neighbours = ", ".join(sorted(sim.topology.neighbours(sim.intersection_id)))

    prose = (
        "Every grant on screen is the project's real IntersectionManager "
        "answering a real reservation request. Demand is scaled up so the "
        "junction stays busy to watch - measured results come from main.py."
    )
    alternates = (
        "Also: . ] next, , [ previous, + = - speed, keypad digits"
    )

    lines = [
        "Autonomous Intersection Manager - live visualiser",
        "",
        f"Junction   {sim.intersection_id} at "
        f"({sim.node.world_x:.0f}, {sim.node.world_y:.0f}) m",
        f"           adjacent to {neighbours}",
        f"Policy     FIFO over a {GRID_ROWS}x{GRID_COLS} grid of "
        f"{TILE_M:.1f} m tiles",
        f"Demand     {sim.density}, {real_rate:.0f} veh/hr "
        f"(shown at {DEMO_DEMAND_MULTIPLIER}x)",
        f"Speed      x{speed:g}",
        "",
        # Everything below is wrapped to the same width. Hand-wrapping these
        # let a line slip past the limit and stretch the box around the rest,
        # which is what the wrapping was added to prevent.
        *textwrap.wrap(prose, BANNER_WIDTH),
        "",
        *_wrapped_controls(len(sim.topology.nodes)),
        *textwrap.wrap(alternates, BANNER_WIDTH),
    ]

    inner = max(len(text) for text in lines) + 4
    print()
    print("+" + "-" * inner + "+")
    for text in lines:
        print("|  " + text.ljust(inner - 2) + "|")
    print("+" + "-" * inner + "+")
    print()


def main() -> None:
    parser = argparse.ArgumentParser(description="AIM Intersection Visualizer")
    parser.add_argument("--density", choices=list(DENSITY_RATES.keys()), default="moderate")
    parser.add_argument("--speed", type=float, default=1.0, help="Simulation speed multiplier")
    parser.add_argument("--intersection", default=DEFAULT_INTERSECTION,
                        help=f"Which junction of the network to watch "
                             f"(default: {DEFAULT_INTERSECTION})")
    args = parser.parse_args()
    # Clamped here so the banner reports the speed that will actually be used.
    args.speed = clamp_speed(args.speed)

    sim      = IntersectionSim(density=args.density, intersection_id=args.intersection)
    print_welcome(sim, args.speed)

    pygame.init()
    screen = pygame.display.set_mode((WIN_W, WIN_H))
    pygame.display.set_caption("Autonomous Intersection Manager — Visualization")
    clock = pygame.time.Clock()

    font_sm = pygame.font.SysFont("monospace", 11)
    font_md = pygame.font.SysFont("monospace", 13, bold=True)
    font_lg = pygame.font.SysFont("monospace", 16, bold=True)

    renderer = Renderer(screen, font_sm, font_md, font_lg)
    step_budget = 0.0
    fps      = 60

    view = ViewState(sim=sim, speed=args.speed, paused=False, density=args.density)

    while True:
        view = pump_events(view)
        if view.quit:
            pygame.quit()
            sys.exit()

        sim, speed, paused = view.sim, view.speed, view.paused

        if not paused:
            steps, step_budget = steps_this_frame(step_budget, speed)
            for _ in range(steps):
                sim.step()

        renderer.draw(sim, speed, paused)
        clock.tick(fps)


if __name__ == "__main__":
    main()
