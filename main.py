"""
Autonomous Intersection Manager — Entry Point
Course 20973: Workshop in Autonomous Systems Simulation

Usage:
    # Run with CarlaSimMock (macOS / no CARLA):
    python main.py --mock

    # Run with live CARLA (Ubuntu/Windows):
    python main.py --host localhost --port 2000
"""
from __future__ import annotations
import argparse
import yaml

from src.carla_interface.carla_sim_mock import CarlaSimMock
from src.carla_interface.carla_adapter import CarlaAdapter, CARLA_AVAILABLE
from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.analytics.data_collector import DataCollector
from src.analytics.metrics_aggregator import MetricsAggregator
from src.state.tile_grid import TileGrid


def load_config(path: str = "config/simulation_config.yaml") -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def main() -> None:
    parser = argparse.ArgumentParser(description="Autonomous Intersection Manager")
    parser.add_argument("--mock", action="store_true", help="Use CarlaSimMock instead of live CARLA")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--config", default="config/simulation_config.yaml")
    args = parser.parse_args()

    config = load_config(args.config)

    # --- Interface selection (Dependency Inversion in action) ---
    if args.mock or not CARLA_AVAILABLE:
        print("[main] Using CarlaSimMock — no CARLA server required.")
        carla = CarlaSimMock()
    else:
        print(f"[main] Connecting to CARLA at {args.host}:{args.port}")
        carla = CarlaAdapter()

    carla.connect(host=args.host, port=args.port)

    # --- Build core components ---
    grid_cfg = config.get("tile_grid", {})
    tile_grid = TileGrid(rows=grid_cfg.get("rows", 10), cols=grid_cfg.get("cols", 10))

    policy = FIFOPolicy()
    manager = IntersectionManager(intersection_id="INT_01", policy=policy)
    collector = DataCollector()
    aggregator = MetricsAggregator()

    print(f"[main] Tile grid: {tile_grid}")
    print(f"[main] Manager: {manager}")
    print("[main] Ready. TODO: wire up VehicleAgents and simulation loop.")

    # TODO: initialise VehicleSpawner, WorldStateProvider, IntersectionNetwork
    # TODO: run main simulation loop (tick CARLA, refresh world state, tick agents)

    carla.disconnect()


if __name__ == "__main__":
    main()
