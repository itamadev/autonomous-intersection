"""
Autonomous Intersection Manager — Entry Point
Course 20973: Workshop in Autonomous Systems Simulation

Usage:
    # Full experiment grid, 3 repeats per scenario, with plots:
    python main.py --all --repeats 3 --plots

    # Replay the busiest hour in the observed traffic data:
    python main.py --peak-hour

    # Watch a single density run in the SUMO GUI:
    python main.py --gui --density light

    # Run against SimMock — no simulator process, used by CI:
    python main.py --mock --all
"""
from __future__ import annotations
import argparse
import sys

from src.analytics.scenario_runner import make_scenario_runner
from src.analytics.traffic_density import TrafficDensity
from src.analytics.baseline import WebsterBaseline
from src.analytics.results_exporter import ResultsExporter
from src.config.config_error import ConfigError
from src.config.simulation_config import SimulationConfig
from src.state.traffic_volume_config import TrafficVolumeConfig

BASELINE_POLICY = "Webster"

# How each scheduling policy is named in the CSVs and on the plots. Taken from
# the configured policy rather than fixed: labelling a priority run "FIFO" files
# every row and figure under a policy that did not produce them, which is the
# silently-wrong run the config loader exists to prevent.
_POLICY_LABELS = {"fifo": "FIFO", "priority": "Priority"}


def aim_policy_label(config: SimulationConfig) -> str:
    """Name for the policy under test, as it appears in results."""
    return _POLICY_LABELS[config.scheduling_policy]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Autonomous Intersection Manager")

    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sumo", action="store_true",
                      help="Run against a live SUMO process over TraCI (the default)")
    mode.add_argument("--mock", action="store_true",
                      help="Run against SimMock — no simulator process required")

    what = parser.add_mutually_exclusive_group()
    what.add_argument("--all", action="store_true",
                      help="Run all 4 density levels for both AIM and Webster baseline")
    what.add_argument("--density",
                      choices=["light", "moderate", "heavy", "saturated"],
                      help="Run a single density level (AIM only)")
    what.add_argument("--hour", type=int, metavar="H",
                      help="Replay the demand observed at hour H (0-23), AIM vs baseline")
    what.add_argument("--peak-hour", action="store_true",
                      help="Replay the busiest hour in the traffic dataset")

    parser.add_argument("--repeats", type=int, default=1, metavar="N",
                        help="Repetitions per scenario with different seeds. "
                             "N>1 reports mean +/- standard deviation (default: 1)")
    parser.add_argument("--plots", action="store_true",
                        help="Write KPI comparison plots to the output directory")
    parser.add_argument("--gui", action="store_true",
                        help="Launch sumo-gui instead of headless sumo")
    parser.add_argument("--policy", choices=["fifo", "priority"],
                        help="Scheduling policy under test, overriding the "
                             "config. 'priority' lets emergency traffic "
                             "pre-empt ordinary reservations")
    parser.add_argument("--emergency-share", type=float, metavar="F",
                        help="Fraction of vehicles spawned as emergency traffic, "
                             "0.0 to 1.0. Only meaningful with --policy priority, "
                             "which is the only policy that treats them "
                             "differently")
    parser.add_argument("--config", default="config/simulation_config.yaml")
    parser.add_argument("--duration", type=int, default=None,
                        help="Override scenario duration, in simulated seconds")
    parser.add_argument("--output-dir", default="results",
                        help="Directory for CSV and plot output (default: results/)")
    return parser


def baseline_for(runner, density: TrafficDensity):
    """
    Webster controller calibrated to the demand this runner actually uses.

    Taken from the runner rather than from the module default, so a density
    configured in the YAML times the signal for the traffic it will really see.
    """
    return WebsterBaseline(runner.spawn_rate_for(density)).handle_request


def run_density_grid(runner, exporter, args, aim_policy: str) -> None:
    """The headline experiment: every density level, both controllers."""
    if args.repeats > 1:
        print(f"\n[main] Running AIM and baseline — 4 densities x {args.repeats} repeats …")
        for density in TrafficDensity:
            exporter.add_summaries([
                runner.run_repeated(density, aim_policy, repeats=args.repeats),
                runner.run_repeated(
                    density, BASELINE_POLICY, repeats=args.repeats,
                    request_handler=baseline_for(runner, density),
                    simulator_right_of_way=True,
                ),
            ])
        exporter.add_results(runner.results)
        return

    print("\n[main] Running AIM — all 4 densities …")
    exporter.add_results(runner.run_all(aim_policy))
    runner.print_summary()

    print("\n[main] Running Webster baseline — all 4 densities …")
    exporter.add_results([
        runner.run_scenario(
            density, BASELINE_POLICY,
            request_handler=baseline_for(runner, density),
            # A signalised junction keeps its ordinary right-of-way rules;
            # only AIM replaces them.
            simulator_right_of_way=True,
        )
        for density in TrafficDensity
    ])


def run_calibrated(runner, exporter, args, config, aim_policy: str) -> None:
    """
    Replay a real hour's demand through both controllers.

    This is the bridge from a parameter sweep to a claim about actual traffic:
    the density grid shows how the controllers scale, this shows what the
    junction would have done on a real evening.
    """
    volumes = TrafficVolumeConfig.from_csv(config.traffic_volume_csv)
    hour = volumes.peak_hour().hour if args.peak_hour else args.hour
    if args.repeats > 1:
        print(f"[main] Note: --repeats {args.repeats} does not apply to a "
              f"calibrated replay; running one pass per controller.")
    observed = volumes.spawn_rate_at(hour) * 3600.0
    label = "peak hour" if args.peak_hour else f"hour {hour:02d}"
    print(f"\n[main] Replaying {label} — {observed:.0f} veh/hr observed …")

    results = [
        runner.run_calibrated_scenario(hour, aim_policy, volumes),
        runner.run_calibrated_scenario(
            hour, BASELINE_POLICY, volumes,
            request_handler=WebsterBaseline(volumes.spawn_rate_at(hour)).handle_request,
            simulator_right_of_way=True,
        ),
    ]
    for metrics in results:
        print(metrics)
    exporter.add_results(results)

    # Named for the hour that was actually replayed. A fixed filename would let
    # `--hour 8` silently overwrite the peak-hour results the report cites.
    filename = "peak_hour_results.csv" if args.peak_hour else f"hour_{hour:02d}_results.csv"
    runner.export_csv(f"{args.output_dir}/{filename}")


def write_plots(exporter, output_dir: str) -> None:
    """Render KPI figures, reporting clearly if matplotlib is absent."""
    try:
        from src.analytics.kpi_plots import write_all_plots
    except ImportError:
        print("[main] Plots skipped — matplotlib is not installed "
              "(pip install -r requirements.txt).")
        return
    written = write_all_plots(exporter, output_dir)
    for path in written:
        print(f"[main] Wrote {path}")


def validate_arguments(args) -> None:
    """
    Reject command-line values that cannot produce a meaningful run.

    Caught here rather than deep in the runner, so the user gets one clear line
    instead of a traceback out of the tick loop — and, for a missing run mode,
    before a SUMO process has been started for a run that was never going to
    happen. With --gui that meant a window opening and closing again.
    """
    problems = []
    if not (args.all or args.density or args.peak_hour or args.hour is not None):
        problems.append(
            "no run mode given. Use one of: --all, --density <level>, "
            "--hour <H>, --peak-hour. Flags like --duration and --gui modify a "
            "run; they do not select one"
        )
    if args.repeats < 1:
        problems.append(f"--repeats must be at least 1, got {args.repeats}")
    if args.duration is not None and args.duration < 1:
        problems.append(f"--duration must be at least 1 second, got {args.duration}")
    if args.hour is not None and not 0 <= args.hour <= 23:
        problems.append(f"--hour must be between 0 and 23, got {args.hour}")
    if args.emergency_share is not None and not 0.0 <= args.emergency_share <= 1.0:
        problems.append(
            f"--emergency-share must be between 0 and 1, got {args.emergency_share}"
        )
    if args.emergency_share and args.policy == "fifo":
        problems.append(
            "--emergency-share has no effect with --policy fifo, which treats "
            "every vehicle alike. Use --policy priority"
        )
    if problems:
        raise ConfigError(problems)


def print_gui_welcome(config: SimulationConfig) -> None:
    """
    Explain the SUMO window before it opens and takes the focus.

    What SUMO shows is not self-explanatory here: right-of-way is switched off,
    so a viewer who knows SUMO sees vehicles crossing a junction with no signals
    and no priority rules and reasonably concludes it is broken. This is the
    moment to say that the reservation protocol is what is holding them apart.
    """
    lines = [
        "SUMO GUI is opening.",
        "",
        f"Network    {config.sumo_net_file}",
        f"Policy     {config.scheduling_policy}, "
        f"{config.tile_rows}x{config.tile_cols} tiles of {config.tile_size_m} m",
        "",
        "Press Play in the toolbar to start stepping, and raise the delay",
        "slider if vehicles move too fast to follow.",
        "",
        "The junctions have no signals and SUMO's own right-of-way checks are",
        "switched off: every vehicle you see crossing has been granted the tiles",
        "it occupies by an IntersectionManager. Nothing else is keeping them",
        "apart, which is why a collision here would be a real result.",
        "",
        "This window is the run being measured. For a schematic view of the",
        "protocol itself - the tile grid, and each request as it is answered -",
        "run scripts/visualize.py. That one is a demonstration with its own",
        "simplified motion, so no reported figure comes from it.",
    ]
    inner = max(len(text) for text in lines) + 4
    print()
    print("+" + "-" * inner + "+")
    for text in lines:
        print("|  " + text.ljust(inner - 2) + "|")
    print("+" + "-" * inner + "+")
    print()


def load_configuration(args) -> SimulationConfig:
    """Load the file, then apply command-line overrides through validation."""
    config = SimulationConfig.load(args.config)
    overrides = {}
    if args.duration is not None:
        overrides["scenario_duration_s"] = args.duration
    if args.gui:
        overrides["sumo_gui"] = True
    if args.policy is not None:
        overrides["scheduling_policy"] = args.policy
    if args.emergency_share is not None:
        overrides["emergency_share"] = args.emergency_share
    return config.override(**overrides) if overrides else config


def main() -> None:
    args = build_parser().parse_args()

    try:
        validate_arguments(args)
        config = load_configuration(args)
    except ConfigError as exc:
        print(f"[main] {exc}", file=sys.stderr)
        raise SystemExit(2) from None

    # SUMO is the platform; --mock is the explicit opt-out for CI and offline work.
    use_sumo = not args.mock
    if use_sumo:
        print(f"[main] Starting SUMO — {config.sumo_config_file}")
        if config.sumo_gui:
            print_gui_welcome(config)
    else:
        print("[main] Using SimMock — no simulator process required.")

    # Building the runner is where configured paths are first opened, so a
    # mistyped or unbuilt file surfaces here rather than at load time. It is
    # still a configuration problem and deserves the same one-line report as
    # one caught by the loader, not a traceback through sumolib.
    try:
        runner = make_scenario_runner(config, use_sumo=use_sumo)
    except ConfigError as exc:
        print(f"[main] {exc}", file=sys.stderr)
        raise SystemExit(2) from None

    print(f"[main] Network: {runner.network}")
    print(f"[main] Tick rate: {runner.tick_rate} ticks/s, "
          f"duration: {runner.scenario_duration_s}s per scenario")

    aim_policy = aim_policy_label(config)
    exporter = ResultsExporter()

    try:
        if args.peak_hour or args.hour is not None:
            run_calibrated(runner, exporter, args, config, aim_policy)

        elif args.density:
            density = TrafficDensity[args.density.upper()]
            print(f"\n[main] Running AIM — {density.name} density …")
            if args.repeats > 1:
                summary = runner.run_repeated(density, aim_policy, repeats=args.repeats)
                print(summary)
                exporter.add_summaries([summary])
                exporter.add_results(runner.results)
            else:
                metrics = runner.run_scenario(density, aim_policy)
                print(metrics)
                exporter.add_results([metrics])
            runner.export_csv(f"{args.output_dir}/aim_results.csv", policy_name=aim_policy)

        elif args.all:
            run_density_grid(runner, exporter, args, aim_policy)
            runner.export_csv(f"{args.output_dir}/aim_results.csv",
                              policy_name=aim_policy)
            runner.export_csv(f"{args.output_dir}/baseline_results.csv",
                              policy_name=BASELINE_POLICY)

    except ConfigError as exc:
        # The calibrated runs open the traffic-volume CSV only once they start,
        # so a wrong path for it lands here rather than at load time. It is the
        # same class of mistake and gets the same one-line report.
        print(f"[main] {exc}", file=sys.stderr)
        raise SystemExit(2) from None
    finally:
        runner.disconnect()

    exporter.export_csv(f"{args.output_dir}/comparison.csv")
    if exporter.has_summaries:
        exporter.export_summary_csv(f"{args.output_dir}/summary.csv")
        print("\n[main] === Comparison (mean +/- standard deviation) ===")
        exporter.print_summary_comparison()
    else:
        print("\n[main] === Comparison ===")
        exporter.print_comparison()

    if args.plots:
        write_plots(exporter, args.output_dir)

    print("\n[main] Done.")


if __name__ == "__main__":
    main()
