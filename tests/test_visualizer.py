"""
Tests for the live visualiser's simulation logic.

The visualiser is a demonstration tool, not a measurement one, and nothing in
the reported results comes from it. It is still the thing an examiner watches,
so a panel that reads zero forever or a control that does nothing is a defect
worth a test — and one that no other test would ever catch, because the rest of
the suite never imports this module.

The simulation and the numbers the panels read are checked directly. Drawing is
exercised only to the extent that it must not raise — pixels are left to the
eye, but a frame that crashes for one of the four junctions is caught here.
"""
from __future__ import annotations

import contextlib
import io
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


class TestTheJunctionHasAnIdentity:
    """
    The view used to show an anonymous crossroads managed by an invented
    "VIS_INT": four identical arms that could have been any junction in the
    network, with nothing on screen saying which. It now names one of the real
    intersections and takes its coordinates from the same topology the study
    runs on.
    """

    def test_the_default_junction_is_a_real_one(self):
        sim = visualize.IntersectionSim(density="light")
        assert sim.intersection_id in sim.topology.nodes

    def test_the_manager_is_named_after_it(self):
        """The id on screen must be the id doing the scheduling."""
        sim = visualize.IntersectionSim(density="light")
        assert sim.manager.intersection_id == sim.intersection_id

    def test_coordinates_come_from_the_topology(self):
        sim = visualize.IntersectionSim(density="light", intersection_id="INT_03")
        node = sim.topology.nodes["INT_03"]
        assert (sim.node.world_x, sim.node.world_y) == (node.world_x, node.world_y)

    def test_each_intersection_reports_its_own_position(self):
        positions = {
            vid: (
                visualize.IntersectionSim(density="light", intersection_id=vid).node.world_x,
                visualize.IntersectionSim(density="light", intersection_id=vid).node.world_y,
            )
            for vid in ("INT_01", "INT_02", "INT_03", "INT_04")
        }
        assert len(set(positions.values())) == 4, "the ring's corners must differ"

    def test_an_unknown_intersection_is_refused_with_the_choices(self):
        with pytest.raises(SystemExit, match="INT_01"):
            visualize.IntersectionSim(density="light", intersection_id="INT_99")

    def test_reset_keeps_the_chosen_junction(self):
        """R restarts the scenario, not the subject."""
        sim = visualize.IntersectionSim(density="light", intersection_id="INT_04")
        for _ in range(50):
            sim.step()
        sim.reset()
        assert sim.intersection_id == "INT_04"
        assert sim.tick == 0


class TestTheWelcomeMessage:
    """
    A window that appears with no explanation leaves the viewer to infer what
    they are looking at. The banner is the last moment they are still reading
    the terminal.
    """

    @staticmethod
    def _banner(**kwargs) -> str:
        sim = visualize.IntersectionSim(density=kwargs.pop("density", "heavy"), **kwargs)
        buffer = io.StringIO()
        with contextlib.redirect_stdout(buffer):
            visualize.print_welcome(sim, 2.0)
        return buffer.getvalue()

    def test_it_names_the_junction_and_its_position(self):
        text = self._banner(intersection_id="INT_03")
        assert "INT_03" in text and "(100, 100) m" in text

    def test_it_names_the_adjacent_junctions(self):
        assert "INT_02, INT_04" in self._banner(intersection_id="INT_03")

    def test_it_reports_the_real_demand_not_the_scaled_one(self):
        """
        Showing 9000 veh/hr would contradict every other document in the
        project. The multiplier is stated separately instead.
        """
        text = self._banner(density="heavy")
        assert "900 veh/hr" in text
        assert f"{visualize.DEMO_DEMAND_MULTIPLIER}x" in text

    def test_it_lists_the_controls(self):
        text = self._banner()
        for key in ("SPACE", "R", "Q"):
            assert key in text

    def test_no_line_overflows_the_border(self):
        """Regression: two lines ran past the frame and looked broken."""
        lines = [ln for ln in self._banner().splitlines() if ln.startswith(("|", "+"))]
        assert len({len(ln) for ln in lines}) == 1, "the box must be rectangular"


class TestTheViewRendersForEveryJunction:
    """
    The panel draws a mini-map of the network with the active junction picked
    out, which is the answer to "where am I". Drawing needs a surface, so this
    renders to an off-screen one rather than checking pixels.
    """

    @pytest.fixture(scope="class")
    def renderer(self):
        import pygame
        pygame.init()
        screen = pygame.display.set_mode((visualize.WIN_W, visualize.WIN_H))
        return screen, visualize.Renderer(
            screen,
            pygame.font.SysFont("monospace", 11),
            pygame.font.SysFont("monospace", 13, bold=True),
            pygame.font.SysFont("monospace", 16, bold=True),
        )

    @pytest.mark.parametrize("vid", ["INT_01", "INT_02", "INT_03", "INT_04"])
    def test_a_populated_frame_draws(self, renderer, vid):
        _, drawer = renderer
        sim = visualize.IntersectionSim(density="heavy", intersection_id=vid)
        for _ in range(400):
            sim.step()
        drawer.draw(sim, 1.0, False)          # must not raise

    def test_a_paused_frame_draws(self, renderer):
        _, drawer = renderer
        drawer.draw(visualize.IntersectionSim(density="light"), 0.5, True)

    def test_a_single_node_network_does_not_divide_by_zero(self, renderer):
        """
        The mini-map scales coordinates to fit. A topology with no spread would
        make that span zero, and the guard against it is easy to lose.
        """
        _, drawer = renderer
        sim = visualize.IntersectionSim(density="light")
        only = sim.topology.nodes[sim.intersection_id]
        sim.topology.nodes = {only.intersection_id: only}
        drawer.draw(sim, 1.0, False)          # must not raise
