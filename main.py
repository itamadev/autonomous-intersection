"""
Autonomous Intersection Manager — Entry Point
Course 20973: Workshop in Autonomous Systems Simulation

Usage:
    # Run the full experiment grid against live SUMO:
    python main.py --all

    # Watch a single density run in the SUMO GUI:
    python main.py --gui --density light

    # Run against SimMock — no simulator process, used by CI:
    python main.py --mock --all
"""
from __future__ import annotations
import argparse
import yaml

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
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sumo", action="store_true",
                      help="Run against a live SUMO process over TraCI (the default)")
    mode.add_argument("--mock", action="store_true",
                      help="Run against SimMock — no simulator process required")
    parser.add_argument("--gui", action="store_true",
                        help="Launch sumo-gui instead of headless sumo")
    parser.add_argument("--config", default="config/simulation_config.yaml")
    parser.add_argument("--all", action="store_true",
                        help="Run all 4 density levels for both AIM and Webster baseline")
    parser.add_argument("--density",
                        choices=["light", "moderate", "heavy", "saturated"],
                        default=None,
                        help="Run a single density level (AIM only)")
    parser.add_argument("--duration", type=int, default=None,
                        help="Override scenario duration, in simulated seconds")
    parser.add_argument("--output-dir", default="results",
                        help="Directory for CSV output files (default: results/)")
    args = parser.parse_args()

    config = load_config(args.config)
    if args.duration is not None:
        config.setdefault("scenario", {})["duration_seconds"] = args.duration
    if args.gui:
        config.setdefault("sumo", {})["gui"] = True

    # SUMO is the platform; --mock is the explicit opt-out for CI and offline work.
    use_sumo = not args.mock
    if use_sumo:
        print(f"[main] Starting SUMO — {config.get('sumo', {}).get('config_file')}")
    else:
        print("[main] Using SimMock — no simulator process required.")

    runner = make_scenario_runner(config, use_sumo=use_sumo)
    print(f"[main] Network: {runner.network}")
    print(f"[main] Tick rate: {runner.tick_rate} ticks/s, "
          f"duration: {runner.scenario_duration_s}s per scenario")

    exporter = ResultsExporter()

    try:
        # --- Run AIM scenarios ---
        if args.density:
            density = TrafficDensity[args.density.upper()]
            print(f"\n[main] Running AIM — {density.name} density …")
            m = runner.run_scenario(density, "FIFO")
            print(m)
            exporter.add_results([m])
            runner.export_csv(f"{args.output_dir}/aim_results.csv", policy_name="FIFO")
        elif args.all:
            print("\n[main] Running AIM — all 4 densities …")
            aim_results = runner.run_all("FIFO")
            runner.export_csv(f"{args.output_dir}/aim_results.csv", policy_name="FIFO")
            runner.print_summary()
            exporter.add_results(aim_results)

            # --- Run Webster baseline for comparison ---
            print("\n[main] Running Webster baseline — all 4 densities …")
            baseline_results = [
                runner.run_scenario(
                    d, "Webster",
                    request_handler=WebsterBaseline(DENSITY_SPAWN_RATES[d]).handle_request,
                    # A signalised junction keeps its ordinary right-of-way
                    # rules; only AIM replaces them.
                    simulator_right_of_way=True,
                )
                for d in TrafficDensity
            ]
            runner.export_csv(f"{args.output_dir}/baseline_results.csv", policy_name="Webster")
            exporter.add_results(baseline_results)

            exporter.export_csv(f"{args.output_dir}/comparison.csv")
            print("\n[main] === Comparison ===")
            exporter.print_comparison()
        else:
            print("[main] No run mode specified. Use --all or --density <level>.")
    finally:
        runner.disconnect()

    print("\n[main] Done.")


if __name__ == "__main__":
    main()
