"""
KPI comparison figures for the AIM vs fixed-signal study.

Importing this module requires matplotlib. Callers that must tolerate its
absence should catch ImportError — main.py does, and reports the run as
plot-less rather than failing the experiment.

Figures are rendered for print: a single light surface, no dark variant, since
they are destined for the written report rather than a screen with a theme
toggle.
"""
from __future__ import annotations

from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")           # headless: write files, never open a window
import matplotlib.pyplot as plt

# --- Palette -----------------------------------------------------------------
# Categorical slots 1 and 2 of the reference palette, in fixed order: AIM always
# blue, baseline always orange, in every figure. Validated as a pair for
# colour-vision deficiency and for contrast against the light surface, so the
# two series stay distinguishable to a protan or tritan reader.
SERIES_AIM = "#2a78d6"
SERIES_BASELINE = "#eb6834"

SURFACE = "#fcfcfb"
INK_PRIMARY = "#0b0b0b"
INK_SECONDARY = "#52514e"
INK_MUTED = "#898781"
GRIDLINE = "#e1e0d9"
AXIS = "#c3c2b7"

# Demand behind each density label, so the x-axis shows what was actually run
# rather than only a name.
DENSITY_ORDER: Tuple[str, ...] = ("Light", "Moderate", "Heavy", "Saturated")
DENSITY_DEMAND: Dict[str, int] = {
    "Light": 200, "Moderate": 500, "Heavy": 900, "Saturated": 1200,
}

AIM_LABEL = "AIM (reservation)"
BASELINE_LABEL = "Fixed signal (Webster)"

# Policy name the baseline runs are filed under, which is what identifies every
# other series as the controller under test.
BASELINE_POLICY = "Webster"

_BAR_WIDTH = 0.34
_BAR_GAP = 0.02          # surface gap between the two bars of a pair


class _Series:
    """Means and spreads for one policy across the density levels."""

    def __init__(self, values: Dict[str, Tuple[float, float]]) -> None:
        self._values = values

    def means(self, scenarios: Sequence[str]) -> List[float]:
        return [self._values.get(s, (0.0, 0.0))[0] for s in scenarios]

    def spreads(self, scenarios: Sequence[str]) -> List[float]:
        return [self._values.get(s, (0.0, 0.0))[1] for s in scenarios]

    def has(self, scenario: str) -> bool:
        """Whether this series carries a measurement for the given scenario."""
        return scenario in self._values


def _collect(exporter, metric: str) -> Dict[str, _Series]:
    """
    Pull (mean, spread) per scenario per policy for one metric.

    Prefers repeated-run summaries, which carry a real spread. Falls back to
    individual runs with a spread of zero — the figure then honestly shows no
    error bars, because a single run has no measured variability.
    """
    summary_fields = {
        "wait": ("mean_wait_time", "std_wait_time"),
        "p95": ("mean_p95_wait_time", "std_p95_wait_time"),
        "throughput": ("mean_throughput_vpm", "std_throughput_vpm"),
        "denial": ("mean_denial_rate", "std_denial_rate"),
    }
    result_fields = {
        "wait": "mean_wait_time",
        "p95": "p95_wait_time",
        "throughput": "mean_throughput_vpm",
        "denial": "denial_rate",
    }

    by_policy: Dict[str, Dict[str, Tuple[float, float]]] = {}

    if exporter.has_summaries:
        mean_attr, std_attr = summary_fields[metric]
        for s in exporter.summaries:
            by_policy.setdefault(s.policy_name, {})[s.scenario_name] = (
                getattr(s, mean_attr), getattr(s, std_attr)
            )
    else:
        attr = result_fields[metric]
        for m in exporter.results:
            by_policy.setdefault(m.policy_name, {})[m.scenario_name] = (
                getattr(m, attr), 0.0
            )

    return {policy: _Series(values) for policy, values in by_policy.items()}


def _aim_series(
    series: Dict[str, _Series], aim_policy: Optional[str]
) -> Optional[_Series]:
    """
    The series for the controller under test.

    Looked up by name when the caller knows it, which main.py does — it chose
    the label. Falling back to "whatever is not the baseline" keeps a caller
    that does not know honest: the figures used to ask for the literal name
    "FIFO", so `--policy priority --plots` silently wrote nothing at all.
    """
    if aim_policy is not None:
        return series.get(aim_policy)
    candidates = [name for name in series if name != BASELINE_POLICY]
    return series[candidates[0]] if len(candidates) == 1 else None


def _style_axes(ax, ylabel: str) -> None:
    """Recessive chrome: horizontal hairline grid, no box, muted tick labels."""
    ax.set_facecolor(SURFACE)
    ax.set_axisbelow(True)
    ax.yaxis.grid(True, color=GRIDLINE, linewidth=0.8, linestyle="-")
    ax.xaxis.grid(False)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(AXIS)
    ax.spines["bottom"].set_linewidth(1.0)
    ax.tick_params(axis="both", length=0, colors=INK_MUTED, labelsize=9)
    ax.set_ylabel(ylabel, color=INK_SECONDARY, fontsize=10, labelpad=10)


def _set_headroom(ax, means: Sequence[float], spreads: Sequence[float]) -> None:
    """
    Anchor the axis at zero and leave room above the tallest bar.

    Symmetric margins would drop the axis below zero, and a negative wait time
    or throughput is not a quantity that exists. Headroom above is needed so the
    value labels sit clear of the error bars.
    """
    tallest = max((m + s for m, s in zip(means, spreads, strict=True)), default=0.0)
    ax.set_ylim(0, tallest * 1.22 if tallest > 0 else 1.0)


def _add_legend(ax) -> None:
    """
    Place the legend above the plot area.

    Inside the axes it overlaps the tallest bar and its value label — the first
    grouped pair is exactly where a top-left legend lands.
    """
    legend = ax.legend(
        frameon=False, fontsize=9, ncol=2,
        loc="lower left", bbox_to_anchor=(0.0, 1.0),
        handlelength=1.1, handleheight=1.1, borderpad=0, columnspacing=1.6,
    )
    for text in legend.get_texts():
        text.set_color(INK_SECONDARY)


def _x_labels(
    scenarios: Sequence[str], demand: Optional[Dict[str, float]] = None
) -> List[str]:
    """
    Density name over the demand behind it.

    The demand is passed in rather than looked up, because scenario.densities in
    the configuration decides it: a run at 1500 veh/hr was labelled with the
    shipped 900, and the loader goes to considerable lengths elsewhere to
    guarantee that the setting honoured is the one the author wrote. Falls back
    to the shipped figures for a caller that does not know.
    """
    stated = DENSITY_DEMAND if demand is None else demand
    return [
        f"{s}\n{stated[s]:g} veh/hr" if s in stated else s
        for s in scenarios
    ]


def _clipped_error(means: Sequence[float], spreads: Sequence[float]):
    """
    Asymmetric error bars that never dip below zero.

    Every KPI here is non-negative, so a symmetric ±1 SD bar drawn below the
    axis claims a value that cannot occur. It happens whenever the spread
    exceeds the mean — as at light density, where most runs record no denials
    at all and the distribution is strongly skewed. Clipping the lower arm
    shows the same uncertainty without implying an impossible one.
    """
    lower = [min(s, m) for m, s in zip(means, spreads, strict=True)]
    return [lower, list(spreads)]


def _label_bars(ax, bars, spreads, fmt: str) -> None:
    """
    Print each bar's value above it.

    Only eight bars are on screen and the comparison between paired bars is the
    entire point of the figure, so a reader should not have to measure against
    the axis. Placed clear of the error bar so the two never overlap.
    """
    for bar, spread in zip(bars, spreads, strict=True):
        height = bar.get_height()
        ax.annotate(
            fmt.format(height),
            xy=(bar.get_x() + bar.get_width() / 2, height + spread),
            xytext=(0, 4),
            textcoords="offset points",
            ha="center", va="bottom",
            fontsize=8.5, color=INK_SECONDARY,
        )


def _new_figure(title: str, subtitle: str, legend: bool):
    """
    Title and subtitle live on the figure, not the axes, so the band directly
    above the plot is free for the legend to sit in without overlapping either.
    """
    fig, ax = plt.subplots(figsize=(7.4, 4.6), dpi=200)
    fig.patch.set_facecolor(SURFACE)
    fig.text(0.02, 0.965, title, ha="left", va="top",
             fontsize=13, color=INK_PRIMARY, fontweight="bold")
    fig.text(0.02, 0.895, subtitle, ha="left", va="top",
             fontsize=9, color=INK_MUTED)
    # Reserve less vertical room when there is no legend band to fit in.
    fig.subplots_adjust(top=0.78 if legend else 0.84)
    return fig, ax


def _save(fig, path: Path) -> str:
    fig.savefig(path, facecolor=SURFACE, bbox_inches="tight", pad_inches=0.25)
    plt.close(fig)
    return str(path)


def _paired_bar_figure(
    exporter,
    metric: str,
    title: str,
    subtitle: str,
    ylabel: str,
    value_fmt: str,
    path: Path,
    percent: bool = False,
    aim_policy: Optional[str] = None,
    demand: Optional[Dict[str, float]] = None,
) -> Optional[str]:
    """AIM against the baseline across the density levels, with error bars."""
    series = _collect(exporter, metric)
    scenarios = [s for s in DENSITY_ORDER
                 if any(srs.has(s) for srs in series.values())]
    if not scenarios:
        return None

    aim = _aim_series(series, aim_policy)
    baseline = series.get(BASELINE_POLICY)
    if aim is None or baseline is None:
        return None

    positions = range(len(scenarios))
    offset = _BAR_WIDTH / 2 + _BAR_GAP
    scale = 100.0 if percent else 1.0

    fig, ax = _new_figure(title, subtitle, legend=True)

    aim_means = [v * scale for v in aim.means(scenarios)]
    aim_spreads = [v * scale for v in aim.spreads(scenarios)]
    base_means = [v * scale for v in baseline.means(scenarios)]
    base_spreads = [v * scale for v in baseline.spreads(scenarios)]

    error_style = dict(ecolor=INK_MUTED, capsize=3, elinewidth=1.0, capthick=1.0)
    aim_bars = ax.bar([p - offset for p in positions], aim_means,
                      _BAR_WIDTH, label=AIM_LABEL, color=SERIES_AIM,
                      yerr=_clipped_error(aim_means, aim_spreads),
                      error_kw=error_style)
    base_bars = ax.bar([p + offset for p in positions], base_means,
                       _BAR_WIDTH, label=BASELINE_LABEL, color=SERIES_BASELINE,
                       yerr=_clipped_error(base_means, base_spreads),
                       error_kw=error_style)

    _label_bars(ax, aim_bars, aim_spreads, value_fmt)
    _label_bars(ax, base_bars, base_spreads, value_fmt)

    ax.set_xticks(list(positions))
    ax.set_xticklabels(_x_labels(scenarios, demand))
    _style_axes(ax, ylabel)
    _set_headroom(ax, aim_means + base_means, aim_spreads + base_spreads)
    _add_legend(ax)

    return _save(fig, path)


def _denial_rate_figure(
    exporter, path: Path, aim_policy: Optional[str] = None,
    demand: Optional[Dict[str, float]] = None,
) -> Optional[str]:
    """
    AIM's denial rate alone — the baseline's is not comparable.

    A red light refuses every vehicle on a red approach, so a "denial rate" for
    the fixed signal measures the duty cycle of the signal, not contention for
    the junction. Plotting the two together would invite a comparison that means
    nothing.
    """
    series = _aim_series(_collect(exporter, "denial"), aim_policy)
    if series is None:
        return None
    scenarios = [s for s in DENSITY_ORDER if series.has(s)]
    if not scenarios:
        return None

    fig, ax = _new_figure(
        "AIM denial rate rises with demand",
        "Share of reservation requests refused, by traffic density. "
        "Error bars show ±1 SD across repeats.",
        legend=False,
    )

    means = [v * 100 for v in series.means(scenarios)]
    spreads = [v * 100 for v in series.spreads(scenarios)]

    # One series: no legend box — the title names what is plotted.
    bars = ax.bar(range(len(scenarios)), means, _BAR_WIDTH * 1.5,
                  color=SERIES_AIM, yerr=_clipped_error(means, spreads),
                  error_kw=dict(ecolor=INK_MUTED, capsize=3,
                                elinewidth=1.0, capthick=1.0))
    _label_bars(ax, bars, spreads, "{:.1f}%")

    ax.set_xticks(range(len(scenarios)))
    ax.set_xticklabels(_x_labels(scenarios, demand))
    _style_axes(ax, "Requests denied (%)")
    _set_headroom(ax, means, spreads)

    return _save(fig, path)


def write_all_plots(
    exporter, output_dir: str, aim_policy: Optional[str] = None,
    demand: Optional[Dict[str, float]] = None,
) -> List[str]:
    """
    Render every KPI figure and return the paths written.

    Figures with no data are skipped rather than emitted empty, so a partial run
    produces fewer files rather than misleading ones.

    Args:
        aim_policy: Name the controller under test is filed under, as it appears
                    in the results. None picks the one series that is not the
                    baseline. Passed rather than assumed because it used to be
                    the literal "FIFO", so a priority run wrote no figures and
                    said nothing about why.
    """
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)

    spread_note = "Error bars show ±1 SD across repeats."
    candidates = [
        _paired_bar_figure(
            exporter, "wait",
            "AIM removes almost all waiting at the intersection",
            f"Mean time from first reservation request to entry. {spread_note}",
            "Mean wait (s)", "{:.2f}",
            out / "wait_time_comparison.png",
            aim_policy=aim_policy,
            demand=demand,
        ),
        _paired_bar_figure(
            exporter, "throughput",
            "AIM moves more traffic at every demand level",
            f"Vehicles clearing a managed intersection per minute. {spread_note}",
            "Throughput (veh/min)", "{:.1f}",
            out / "throughput_comparison.png",
            aim_policy=aim_policy,
            demand=demand,
        ),
        _paired_bar_figure(
            exporter, "p95",
            "Worst-case waits stay bounded under AIM",
            f"95th percentile wait time — the tail a driver actually notices. {spread_note}",
            "P95 wait (s)", "{:.1f}",
            out / "p95_wait_comparison.png",
            aim_policy=aim_policy,
            demand=demand,
        ),
        _denial_rate_figure(
            exporter, out / "denial_rate_by_density.png",
            aim_policy=aim_policy, demand=demand,
        ),
    ]
    return [path for path in candidates if path is not None]
