"""
Autonomous Intersection Manager — Entry Point
Course 20973: Workshop in Autonomous Systems Simulation

Usage:
    # Run full experiment grid with CarlaSimMock (macOS / no CARLA):
    python main.py --mock --all

    # Run a single density:
    python main.py --mock --density light

    # Run with live CARLA (Ubuntu/Windows):
    python main.py --host localhost --port 2000 --all
"""
from __future__ import annotations
import argparse
import yaml

from src.carla_interface.carla_sim_mock import CarlaSimMock
from src.carla_interface.carla_adapter import CarlaAdapter, CARLA_AVAILABLE
from src.analytics.scenario_runner import (
    TrafficDensity, DENSITY_SPAWN_RATES, make_scenario_runner
)
from src.analytics.baseline import WebsterBaseline
from src.analytics.results_exporter import ResultsExporter


def load_config(path: str = "config/simulation_config.yaml") -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def main() -> None:
    parser = argparse.ArgumentParser(description="Autonomous Intersection Manager")
    parser.add_argument("--mock", action="store_true",
                        help="Use CarlaSimMock instead of live CARLA")
    parser.add_argument("--host", default="localhost")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--config", default="config/simulation_config.yaml")
    parser.add_argument("--all", action="store_true",
                        help="Run all 4 density levels for both AIM and Webster baseline")
    parser.add_argument("--density",
                        choices=["light", "moderate", "heavy", "saturated"],
                        default=None,
                        help="Run a single density level (AIM only)")
    parser.add_argument("--output-dir", default="results",
                        help="Directory for CSV output files (default: results/)")
    args = parser.parse_args()

    config = load_config(args.config)

    # --- Interface selection (Dependency Inversion) ---
    if args.mock or not CARLA_AVAILABLE:
        print("[main] Using CarlaSimMock — no CARLA server required.")
        carla = CarlaSimMock()
    else:
        print(f"[main] Connecting to CARLA at {args.host}:{args.port}")
        carla = CarlaAdapter()

    carla.connect(host=args.host, port=args.port)

    # --- Build ScenarioRunner ---
    runner = make_scenario_runner(config, carla=carla)
    print(f"[main] Network: {runner._network}")
    print(f"[main] Tick rate: {runner._tick_rate} ticks/s, "
          f"duration: {runner._scenario_duration_s}s per scenario")

    exporter = ResultsExporter()

    # --- Run AIM scenarios ---
    if args.density:
        density = TrafficDensity[args.density.upper()]
        print(f"\n[main] Running AIM — {density.name} density …")
        m = runner.run_scenario(density, "FIFO")
        print(m)
        exporter.add_results([m])
    elif args.all:
        print("\n[main] Running AIM — all 4 densities …")
        aim_results = runner.run_all("FIFO")
        runner.export_csv(f"{args.output_dir}/aim_results.csv")
        runner.print_summary()
        exporter.add_results(aim_results)

        # --- Run Webster baseline for comparison ---
        print("\n[main] Running Webster baseline — all 4 densities …")
        baseline_results = [
            runner.run_scenario(
                d, "Webster",
                request_handler=WebsterBaseline(DENSITY_SPAWN_RATES[d]).handle_request,
            )
            for d in TrafficDensity
        ]
        runner.export_csv(f"{args.output_dir}/baseline_results.csv")
        exporter.add_results(baseline_results)

        exporter.export_csv(f"{args.output_dir}/comparison.csv")
        print("\n[main] === Comparison ===")
        exporter.print_comparison()
    else:
        print("[main] No run mode specified. Use --all or --density <level>.")

    carla.disconnect()
    print("\n[main] Done.")


if __name__ == "__main__":
    main()
