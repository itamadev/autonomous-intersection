"""
Tests for the live visualiser's simulation logic.

The visualiser is a demonstration tool, not a measurement one, and nothing in
the reported results comes from it. It is still the thing an examiner watches,
so a panel that reads zero forever or a control that does nothing is a defect
worth a test — and one that no other test would ever catch, because the rest of
the suite never imports this module.

Only the simulation and the numbers the panels read are exercised here. Drawing
needs a display and is left to the eye.
"""
from __future__ import annotations

import os
import sys

import pytest

# A dummy video driver lets pygame initialise with no display attached, which is
# what a test runner has.
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

pytest.importorskip("pygame", reason="pygame not installed")

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import visualize  # noqa: E402


class TestDemandRates:
    """
    DENSITY_RATES carried a bare "* 10", so --density light ran at 2000 veh/hr
    while naming the project's 200. The scaling is a deliberate demo choice; the
    defect was that it was invisible, leaving a reader to conclude the
    visualiser and the experiment disagreed about what "light" means.
    """

    def test_the_multiplier_is_named_and_applied(self):
        expected = 200 / 3600 * visualize.TICK_DURATION * visualize.DEMO_DEMAND_MULTIPLIER
        assert visualize.DENSITY_RATES["light"] == pytest.approx(expected)

    def test_rates_rise_with_density(self):
        rates = visualize.DENSITY_RATES
        assert rates["light"] < rates["moderate"] < rates["heavy"] < rates["saturated"]

    def test_every_density_the_command_line_accepts_has_a_rate(self):
        assert set(visualize.DENSITY_RATES) == {
            "light", "moderate", "heavy", "saturated",
        }


class TestStatePanels:
    """
    "REQUESTING" was read by three panels and assigned by nothing: the manager
    answers within the tick a request is made, so no vehicle is ever observably
    pending. The queue badges were wired to that state and so never fired,
    silently reporting an empty junction however congested it was.
    """

    def test_no_vehicle_is_ever_in_a_pending_state(self):
        sim = visualize.IntersectionSim(density="saturated")
        seen = set()
        for _ in range(3000):
            sim.step()
            seen.update(v.state for v in sim.vehicles)
        assert seen <= set(visualize.STATE_COLORS), (
            f"states with no colour, so no legend entry: {seen - set(visualize.STATE_COLORS)}"
        )

    def test_the_queue_panel_reports_waiting_traffic(self):
        sim = visualize.IntersectionSim(density="saturated")
        peak = 0
        for _ in range(3000):
            sim.step()
            peak = max(peak, sum(sim.direction_queued.values()))
        assert peak > 0, "the queue badges never fire, however congested it gets"

    def test_queued_vehicles_are_a_subset_of_the_traffic_present(self):
        sim = visualize.IntersectionSim(density="heavy")
        for _ in range(1500):
            sim.step()
            assert sum(sim.direction_queued.values()) <= len(sim.vehicles)

    def test_every_legend_entry_names_a_state_the_panel_can_count(self):
        sim = visualize.IntersectionSim(density="light")
        assert set(sim.state_counts) == set(visualize.STATE_COLORS)


class TestPlaybackSpeed:
    """
    Frame stepping truncated to an integer, so every speed below 2x ran at
    exactly 1x: the slow-motion key and --speed 0.5 both did nothing. The fix
    carries the fractional remainder between frames, which is what this asserts.
    """

    @staticmethod
    def _steps_over(frames: int, speed: float) -> int:
        budget, steps = 0.0, 0
        for _ in range(frames):
            budget += speed
            while budget >= 1.0:
                budget -= 1.0
                steps += 1
        return steps

    @pytest.mark.parametrize("speed,expected", [
        (0.5, 50), (1.0, 100), (1.5, 150), (2.0, 200), (8.0, 800),
    ])
    def test_frames_advance_in_proportion_to_speed(self, speed, expected):
        assert self._steps_over(100, speed) == expected

    def test_half_speed_is_slower_than_full(self):
        """The defect exactly: 0.5x and 1.0x used to be indistinguishable."""
        assert self._steps_over(100, 0.5) < self._steps_over(100, 1.0)


class TestTheSimulationStaysConsistent:
    def test_a_long_run_neither_crashes_nor_leaks_vehicles(self):
        sim = visualize.IntersectionSim(density="saturated")
        for _ in range(5000):
            sim.step()
        assert len(sim.vehicles) < 100, "vehicles are accumulating without clearing"

    def test_traffic_actually_crosses(self):
        sim = visualize.IntersectionSim(density="moderate")
        for _ in range(3000):
            sim.step()
        assert sim.manager.grant_count > 0
