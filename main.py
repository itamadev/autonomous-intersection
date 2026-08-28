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


def baseline_for(runner, density: TrafficDensity, use_sumo: bool = True):
    """
    Webster controller calibrated to the demand one junction actually sees.

    Taken from the runner rather than from the module default, so a density
    configured in the YAML times the signal for the traffic it will really see.

    The *junction* rate, not the network's. Webster's formula describes a single
    junction, and passing it the spawn rate sized the cycle for every vehicle in
    the simulation: on the shipped ring each vehicle crosses two of four
    junctions, so a junction sees half the spawn rate and the cycle came out
    twice as long as it should be. Baseline delay scales with cycle length, so
    the whole AIM-vs-signal comparison was measured against a signal timed for
    twice its traffic.
    """
    return WebsterBaseline(
        runner.junction_arrival_rate_for(density),
        network=None if use_sumo else runner.network,
    ).handle_request


def run_density_grid(runner, exporter, args, aim_policy: str,
                     use_sumo: bool) -> None:
    """The headline experiment: every density level, both controllers."""
    if args.repeats > 1:
        print(f"\n[main] Running AIM and baseline — 4 densities x {args.repeats} repeats …")
        for density in TrafficDensity:
            exporter.add_summaries([
                runner.run_repeated(density, aim_policy, repeats=args.repeats),
                runner.run_repeated(
                    density, BASELINE_POLICY, repeats=args.repeats,
                    request_handler=baseline_for(runner, density, use_sumo),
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
            request_handler=baseline_for(runner, density, use_sumo),
            # A signalised junction keeps its ordinary right-of-way rules;
            # only AIM replaces them.
            simulator_right_of_way=True,
        )
        for density in TrafficDensity
    ])


def run_calibrated(runner, exporter, args, config, aim_policy: str,
                   use_sumo: bool = True) -> None:
    """
    Replay a real hour's demand through both controllers.

    This is the bridge from a parameter sweep to a claim about actual traffic:
    the density grid shows how the controllers scale, this shows what the
    junction would have done on a real evening.
    """
    volumes = TrafficVolumeConfig.from_csv(config.traffic_volume_csv)
    # Checked before peak_hour() is asked for anything. It raises a bare
    # ValueError on an empty dataset — a header-only file, or one whose every
    # row was rejected — which main() does not catch, so --peak-hour produced a
    # traceback past the very guard below that exists to prevent one.
    if not volumes.hours():
        raise ConfigError([
            f"no traffic data was loaded from {config.traffic_volume_csv}, so "
            f"there is no demand to replay"
        ])
    hour = volumes.peak_hour().hour if args.peak_hour else args.hour
    # An hour the dataset has no row for is a configuration problem, and gets the
    # same one-line report as any other. spawn_rate_at raises KeyError by design,
    # which the ConfigError handler around this call cannot catch, so a `--hour`
    # outside the data produced a traceback instead.
    if hour not in volumes.hours():
        raise ConfigError([
            f"the traffic dataset has no row for hour {hour:02d}. "
            f"{config.traffic_volume_csv} covers: "
            f"{', '.join(f'{h:02d}' for h in volumes.hours())}"
        ])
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
            request_handler=WebsterBaseline(
                # As baseline_for(): the signal is timed for one junction's share.
                runner.junction_arrival_rate(volumes.spawn_rate_at(hour)),
                network=None if use_sumo else runner.network,
            ).handle_request,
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


def write_plots(exporter, output_dir: str, aim_policy: str, runner) -> None:
    """
    Render KPI figures, reporting clearly if matplotlib is absent.

    aim_policy is the label this run's results were filed under. The figures
    used to look the series up under the literal name "FIFO", so a priority run
    asked for plots and got an empty directory with no diagnostic.
    """
    try:
        from src.analytics.kpi_plots import write_all_plots
    except ImportError:
        print("[main] Plots skipped — matplotlib is not installed "
              "(pip install -r requirements.txt).")
        return
    written = write_all_plots(
        exporter, output_dir, aim_policy=aim_policy,
        demand=runner.demand_by_scenario(),
    )
    if not written:
        print("[main] No figures written — the results carry no comparable "
              "series to plot.")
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
    if problems:
        raise ConfigError(problems)


def validate_configuration(config: SimulationConfig) -> None:
    """
    Reject a configuration that would produce a silently meaningless run.

    Checked against the *effective* configuration rather than the flags. The
    guard on emergency traffic used to fire only when `--policy fifo` was passed
    explicitly, so with the shipped file — which selects fifo — `--all
    --emergency-share 0.3` passed validation: a third of the vehicles were
    spawned as emergency traffic, FIFOPolicy ignored priority entirely, and the
    results were filed under "FIFO" as though emergency traffic had been
    exercised. A file that sets emergency_share alongside fifo was never checked
    at all.
    """
    if config.emergency_share > 0 and config.scheduling_policy == "fifo":
        raise ConfigError([
            f"emergency traffic is configured (vehicle.emergency_share = "
            f"{config.emergency_share}) but the scheduling policy is 'fifo', "
            f"which treats every vehicle alike, so the run would measure "
            f"nothing about it. Use --policy priority, or set "
            f"scheduling.policy: priority"
        ])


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
        validate_configuration(config)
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
    except RuntimeError as exc:
        # How the SUMO path reports the two most common first-run failures:
        # the Python packages missing, and the binary not on PATH. Neither is a
        # ConfigError, so both used to escape as a traceback through
        # make_scenario_runner — while scripts/visualize.py already survives
        # exactly this and falls back. The two entry points now agree.
        print(f"[main] Could not start the simulator: {exc}", file=sys.stderr)
        raise SystemExit(2) from None

    print(f"[main] Network: {runner.network}")
    print(f"[main] Tick rate: {runner.tick_rate} ticks/s, "
          f"duration: {runner.scenario_duration_s}s per scenario")

    aim_policy = aim_policy_label(config)
    exporter = ResultsExporter()

    try:
        if args.peak_hour or args.hour is not None:
            run_calibrated(runner, exporter, args, config, aim_policy, use_sumo)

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
            run_density_grid(runner, exporter, args, aim_policy, use_sumo)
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
        write_plots(exporter, args.output_dir, aim_policy, runner)

    print("\n[main] Done.")


if __name__ == "__main__":
    main()
