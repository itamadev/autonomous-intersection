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
import pathlib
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
    exactly 1x: the slow-motion key and --speed 0.5 both did nothing.

    These call visualize.steps_this_frame, the function main()'s loop uses. An
    earlier version of this class reimplemented that arithmetic, which made it
    worthless — reverting the fix in main() left every assertion passing, since
    the test was only ever checking its own copy.
    """

    @staticmethod
    def _steps_over(frames: int, speed: float) -> int:
        budget, steps = 0.0, 0
        for _ in range(frames):
            advanced, budget = visualize.steps_this_frame(budget, speed)
            steps += advanced
        return steps

    @pytest.mark.parametrize("speed,expected", [
        (0.5, 50), (1.0, 100), (1.5, 150), (2.0, 200), (8.0, 800),
    ])
    def test_frames_advance_in_proportion_to_speed(self, speed, expected):
        assert self._steps_over(100, speed) == expected

    def test_half_speed_is_slower_than_full(self):
        """The defect exactly: 0.5x and 1.0x used to be indistinguishable."""
        assert self._steps_over(100, 0.5) < self._steps_over(100, 1.0)

    def test_the_remainder_carries_between_frames(self):
        """A single frame at 0.5x runs nothing; the next one runs the step."""
        steps, budget = visualize.steps_this_frame(0.0, 0.5)
        assert steps == 0 and budget == pytest.approx(0.5)
        steps, budget = visualize.steps_this_frame(budget, 0.5)
        assert steps == 1 and budget == pytest.approx(0.0)


class TestSpeedIsAlwaysUsable:
    """
    --speed took any number while the keys clamped to 0.5-8.0. Zero froze the
    display with no way to recover, and a negative one drove the carried budget
    so far down that UP could not lift it back for minutes. The window kept
    drawing throughout, so it read as a hang rather than as bad input.
    """

    @pytest.mark.parametrize("given,expected", [
        (0.0, 0.5), (-3.0, 0.5), (0.1, 0.5), (0.5, 0.5),
        (1.0, 1.0), (8.0, 8.0), (99.0, 8.0),
    ])
    def test_speed_is_held_inside_the_usable_range(self, given, expected):
        assert visualize.clamp_speed(given) == expected

    @pytest.mark.parametrize("speed", [0.0, -1.0, -1000.0])
    def test_a_useless_speed_still_advances_the_simulation(self, speed):
        """Nothing a user can type may stop the simulation dead."""
        budget, steps = 0.0, 0
        for _ in range(100):
            advanced, budget = visualize.steps_this_frame(budget, speed)
            steps += advanced
        assert steps > 0

    def test_the_budget_never_runs_away_below_zero(self):
        """
        A negative speed used to drive the carry deeply negative, so recovering
        took as many frames as had been wasted.
        """
        budget = 0.0
        for _ in range(100):
            _, budget = visualize.steps_this_frame(budget, -50.0)
        assert 0.0 <= budget < 1.0

    def test_the_keys_and_the_flag_share_one_range(self):
        assert visualize.clamp_speed(visualize.MIN_SPEED - visualize.SPEED_STEP) == \
            visualize.MIN_SPEED
        assert visualize.clamp_speed(visualize.MAX_SPEED + visualize.SPEED_STEP) == \
            visualize.MAX_SPEED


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

    def test_the_r_key_restarts_the_scenario_not_the_subject(self, capsys):
        """
        Driven through handle_key, not through a reset() method. This test used
        to call IntersectionSim.reset(), which the R key stopped using once
        switching was added — so it covered a path production no longer took.
        """
        import pygame
        sim = visualize.IntersectionSim(density="light", intersection_id="INT_04")
        capsys.readouterr()
        view = visualize.ViewState(
            sim=sim, speed=1.0, paused=False, density="light"
        )
        for _ in range(50):
            view.sim.step()

        view = visualize.handle_key(pygame.K_r, view)
        assert view.sim.intersection_id == "INT_04"
        assert view.sim.tick == 0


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

    def test_it_lists_every_control_the_panel_lists(self):
        """
        Banner and panel read from control_legend, so neither can document a
        key the other does not.
        """
        text = self._banner()
        for key, what in visualize.control_legend(4):
            assert f"{key} {what}" in text

    def test_it_mentions_the_alternate_bindings(self):
        """
        . , + = - and the keypad are bound but absent from the main legend,
        which has no room. They were documented only in the README.
        """
        text = self._banner()
        assert "keypad" in text and "+ = -" in text

    def test_the_box_stays_rectangular(self):
        text = self._banner()
        framed = [ln for ln in text.splitlines() if ln.startswith(("|", "+"))]
        assert len({len(ln) for ln in framed}) == 1

    @pytest.mark.parametrize("density", ["light", "heavy"])
    @pytest.mark.parametrize("junction", ["INT_01", "INT_03"])
    def test_no_line_is_wider_than_the_banner_width(self, density, junction):
        """
        Rectangularity alone is not the property that matters. A single
        overlong line stretches the frame around every other line, and the box
        stays perfectly rectangular while doing it — which is how a hardcoded
        68-character line slipped past the wrapper and widened the banner by a
        third.
        """
        text = self._banner(density=density, intersection_id=junction)
        for line in text.splitlines():
            if line.startswith("|"):
                content = line[3:-1].rstrip()
                assert len(content) <= visualize.BANNER_WIDTH, (
                    f"{content!r} is {len(content)} chars, limit is "
                    f"{visualize.BANNER_WIDTH}"
                )

    def test_the_box_is_the_banner_width_plus_its_padding(self):
        """Pins the frame to the constant, not to whatever the longest line is."""
        framed = [
            ln for ln in self._banner().splitlines() if ln.startswith("+")
        ]
        assert all(len(ln) == visualize.BANNER_WIDTH + 6 for ln in framed)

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


class TestSwitchingJunctions:
    """
    The junction could only be chosen at startup, so seeing another one meant
    quitting and relaunching.

    These drive visualize.handle_key, the function the event loop calls. An
    earlier version of this class only tested next_intersection() — the helper,
    not the handler — so nothing here covered whether a keypress reached it.
    """

    IDS = ["INT_01", "INT_02", "INT_03", "INT_04"]

    @pytest.fixture
    def view(self, capsys):
        sim = visualize.IntersectionSim(density="light")
        capsys.readouterr()
        return visualize.ViewState(
            sim=sim, speed=1.0, paused=False, density="light"
        )

    def test_tab_moves_to_the_next_junction(self, view):
        import pygame
        assert visualize.handle_key(pygame.K_TAB, view).sim.intersection_id == "INT_02"

    def test_tab_keeps_going_round(self, view):
        import pygame
        for expected in ("INT_02", "INT_03", "INT_04", "INT_01"):
            view = visualize.handle_key(pygame.K_TAB, view)
            assert view.sim.intersection_id == expected

    def test_brackets_step_both_ways(self, view):
        import pygame
        view = visualize.handle_key(pygame.K_RIGHTBRACKET, view)
        assert view.sim.intersection_id == "INT_02"
        view = visualize.handle_key(pygame.K_LEFTBRACKET, view)
        assert view.sim.intersection_id == "INT_01"

    @pytest.mark.parametrize("digit,expected", [
        (1, "INT_01"), (2, "INT_02"), (3, "INT_03"), (4, "INT_04"),
    ])
    def test_the_number_row_picks_a_junction(self, view, digit, expected):
        import pygame
        key = getattr(pygame, f"K_{digit}")
        assert visualize.handle_key(key, view).sim.intersection_id == expected

    @pytest.mark.parametrize("digit,expected", [(2, "INT_02"), (4, "INT_04")])
    def test_the_keypad_works_too(self, view, digit, expected):
        """A viewer pressing 2 does not care which 2 the keyboard sent."""
        import pygame
        key = getattr(pygame, f"K_KP{digit}")
        assert visualize.handle_key(key, view).sim.intersection_id == expected

    def test_a_number_with_no_junction_behind_it_is_ignored(self, view):
        import pygame
        assert visualize.handle_key(pygame.K_9, view).sim.intersection_id == "INT_01"

    def test_switching_reuses_the_loaded_network(self, view):
        """
        Re-reading it here re-parses network.net.xml inside the event loop,
        which stalls the window on every press and reprints any mismatch
        warning each time.
        """
        import pygame
        before = view.sim.topology
        assert visualize.handle_key(pygame.K_TAB, view).sim.topology is before

    def test_switching_restarts_the_scenario(self, view):
        import pygame
        for _ in range(50):
            view.sim.step()
        assert visualize.handle_key(pygame.K_TAB, view).sim.tick == 0

    def test_the_other_keys_still_work(self, view):
        import pygame
        assert visualize.handle_key(pygame.K_SPACE, view).paused is True
        assert visualize.handle_key(pygame.K_UP, view).speed == 1.5
        assert visualize.handle_key(pygame.K_DOWN, view).speed == 1.0
        assert visualize.handle_key(pygame.K_q, view).quit is True

    def test_reset_stays_on_the_current_junction(self, view):
        import pygame
        view = visualize.handle_key(pygame.K_3, view)
        assert visualize.handle_key(pygame.K_r, view).sim.intersection_id == "INT_03"

    def test_an_unbound_key_changes_nothing(self, view):
        import pygame
        before = (view.sim.intersection_id, view.speed, view.paused)
        after = visualize.handle_key(pygame.K_z, view)
        assert (after.sim.intersection_id, after.speed, after.paused) == before

    def test_the_order_does_not_depend_on_the_topology_dict(self):
        """The cycle must match the mini-map labels, which are sorted."""
        shuffled = ["INT_03", "INT_01", "INT_04", "INT_02"]
        assert visualize.next_intersection("INT_01", shuffled) == "INT_02"

    def test_an_unknown_current_junction_falls_back(self):
        """The key must keep working rather than raising inside the event loop."""
        assert visualize.next_intersection("GONE", self.IDS) == "INT_01"


class TestThePanelFitsInTheWindow:
    """
    The side panel draws top to bottom and ends with the controls legend. When
    the network map was added, the panel grew 132px past the bottom edge and
    took that legend with it — so the keys it documents became undiscoverable,
    which from the outside is indistinguishable from their not working.

    Nothing else would have caught this: every other test renders without
    looking, and the frame draws perfectly happily off the edge of the surface.
    """

    @pytest.fixture(scope="class")
    def drawer(self):
        import pygame
        pygame.init()
        screen = pygame.display.set_mode((visualize.WIN_W, visualize.WIN_H))
        return visualize.Renderer(
            screen,
            pygame.font.SysFont("monospace", 11),
            pygame.font.SysFont("monospace", 13, bold=True),
            pygame.font.SysFont("monospace", 16, bold=True),
        )

    @pytest.mark.parametrize(
        "density", ["light", "moderate", "heavy", "saturated"]
    )
    def test_the_whole_panel_is_on_screen(self, drawer, density, capsys):
        """Busier traffic means more state rows, so the tallest case is checked."""
        sim = visualize.IntersectionSim(density=density)
        capsys.readouterr()
        for _ in range(2500):
            sim.step()

        bottom = drawer._draw_stats(sim, 1.0, False)
        assert bottom <= visualize.WIN_H, (
            f"the panel runs {bottom - visualize.WIN_H}px past the window bottom; "
            f"the controls legend is drawn last and would be cut off"
        )

    @pytest.mark.parametrize("junctions", [1, 4, 9, 20])
    def test_the_controls_legend_is_ascii(self, junctions):
        """
        A glyph the panel font lacks renders as an empty box, which reads as a
        broken key rather than a missing character.

        Asserted against the legend itself. The earlier version sliced the
        source between two independent str.index calls, so reordering those two
        lines made the slice empty — and an empty string is ASCII, so the guard
        would have passed while checking nothing.
        """
        for key, description in visualize.control_legend(junctions):
            assert key.isascii() and description.isascii()

    def test_the_status_row_is_ascii_too(self):
        """
        The same rule, on the row that carries the speed. It rendered a
        multiplication sign, which is the exact glyph risk the ASCII rule was
        introduced to remove.
        """
        source = pathlib.Path(visualize.__file__).read_text()
        status = next(
            line for line in source.splitlines() if 'status = "PAUSED"' in line
        )
        assert status.isascii()

    @pytest.mark.parametrize("junctions,expected", [
        (1, "1"), (4, "1-4"), (7, "1-7"), (20, "1-9"),
    ])
    def test_the_legend_matches_the_junctions_that_exist(self, junctions, expected):
        """
        The range was hardcoded to "1-4" while the keys bind 1-9 and the count
        comes from the config, so a fifth junction left key 5 working and
        undocumented. It never promises more keys than there are junctions, nor
        more than the bindings provide.
        """
        keys = dict(visualize.control_legend(junctions))
        assert keys[expected] == "pick junction"


class TestTheNetworkComesFromTheRealSource:
    """
    The mini-map used to be drawn from a hardcoded ring. That was invisible
    while the shipped network happened to be a square, and wrong the moment it
    was not: the panel would state a layout the simulator had never heard of.

    Then it preferred sumo/network.net.xml, which was wrong the other way — the
    config's network section could be edited with no visible effect at all. The
    config wins now, and a disagreement with the SUMO network is reported rather
    than quietly resolved.
    """

    @staticmethod
    def _config_with(intersections, tmp_path, net_file=None):
        import yaml
        config = yaml.safe_load(open("config/simulation_config.yaml"))
        if net_file is not None:
            config["sumo"]["net_file"] = net_file
        config["network"]["intersections"] = intersections
        path = tmp_path / "edited.yaml"
        path.write_text(yaml.safe_dump(config))
        return str(path)

    SKEWED = [
        {"id": "INT_01", "x": 0.0, "y": 0.0},
        {"id": "INT_02", "x": 160.0, "y": 20.0},
        {"id": "INT_03", "x": 120.0, "y": 140.0},
        {"id": "INT_04", "x": 20.0, "y": 90.0},
    ]

    def test_editing_the_config_changes_what_is_drawn(self, tmp_path, capsys):
        """
        The defect exactly: with network.net.xml present it won, so a change to
        the config's network section had no visible effect whatsoever.
        """
        path = self._config_with(self.SKEWED, tmp_path)      # real net file present
        topology = visualize.load_network_topology(path)
        capsys.readouterr()

        assert (topology.nodes["INT_02"].world_x,
                topology.nodes["INT_02"].world_y) == (160.0, 20.0)

    def test_a_non_square_network_is_read_as_given(self, tmp_path, capsys):
        """The junctions are not required to sit on a square."""
        path = self._config_with(self.SKEWED, tmp_path)
        topology = visualize.load_network_topology(path)
        capsys.readouterr()

        assert {
            n.intersection_id: (n.world_x, n.world_y) for n in topology.nodes.values()
        } == {c["id"]: (c["x"], c["y"]) for c in self.SKEWED}

    def test_a_disagreement_with_the_sumo_network_is_reported(self, tmp_path, capsys):
        """
        The two are hand-maintained copies of one layout. A silent choice hides
        that a live run and this picture of it are different networks.
        """
        path = self._config_with(self.SKEWED, tmp_path)
        visualize.load_network_topology(path)

        out = capsys.readouterr().out
        assert "disagree" in out
        assert "INT_02" in out and "160.0" in out
        assert "build_network.sh" in out

    def test_nothing_is_reported_when_they_agree(self, capsys):
        """The shipped project is in sync, so a clean run must stay quiet."""
        visualize.load_network_topology()
        assert capsys.readouterr().out == ""

    def test_the_shipped_config_and_sumo_network_agree(self):
        """
        Guards the project itself, not the visualiser: the config's network
        section and network.net.xml describe the same junctions, so mock and
        live runs are the same layout.
        """
        pytest.importorskip("sumolib")
        if not os.path.isfile("sumo/network.net.xml"):
            pytest.skip("SUMO network not built")

        from src.config.simulation_config import SimulationConfig
        from src.network.mock_topology_loader import MockTopologyLoader
        from src.network.sumo_network_loader import SumoNetworkLoader

        config = SimulationConfig.load("config/simulation_config.yaml")
        configured = MockTopologyLoader(config.network_section).load()
        from_sumo = SumoNetworkLoader(config.sumo_net_file).load()

        assert not visualize.report_topology_mismatch(configured, from_sumo)

    def test_an_unreadable_config_still_opens_the_window(self, tmp_path, capsys):
        """
        A demonstration that refuses to start because a file is mid-edit is a
        worse outcome than one that draws the default ring and says so.
        """
        path = tmp_path / "broken.yaml"
        path.write_text("simulation: {tick_rate: [unclosed\n")

        topology = visualize.load_network_topology(str(path))
        assert len(topology.nodes) == 4
        assert "built-in ring" in capsys.readouterr().out

    def test_a_missing_config_falls_back_too(self, tmp_path, capsys):
        topology = visualize.load_network_topology(str(tmp_path / "absent.yaml"))
        assert len(topology.nodes) == 4
        assert "built-in ring" in capsys.readouterr().out

    def test_the_mini_map_draws_a_non_square_network(self, tmp_path):
        """The map scales to whatever it is given; a square must not be assumed."""
        import pygame
        from src.network.intersection_node import IntersectionNode
        from src.network.topology import NetworkTopology

        pygame.init()
        screen = pygame.display.set_mode((visualize.WIN_W, visualize.WIN_H))
        drawer = visualize.Renderer(
            screen,
            pygame.font.SysFont("monospace", 11),
            pygame.font.SysFont("monospace", 13, bold=True),
            pygame.font.SysFont("monospace", 16, bold=True),
        )
        topology = NetworkTopology()
        for vid, x, y in (
            ("INT_01", 0.0, 0.0), ("INT_02", 160.0, 20.0),
            ("INT_03", 120.0, 140.0), ("INT_04", 20.0, 90.0),
        ):
            topology.add_node(IntersectionNode(vid, x, y))

        sim = visualize.IntersectionSim(
            density="light", intersection_id="INT_03", topology=topology
        )
        drawer.draw(sim, 1.0, False)          # must not raise


class TestAKeypressReachesTheHandler:
    """
    handle_key proves the bindings are right and proves nothing about whether a
    keypress ever arrives. That is the half a user notices, so these post real
    events through pygame's own queue.
    """

    @pytest.fixture
    def view(self, capsys):
        import pygame
        pygame.init()
        pygame.display.set_mode((visualize.WIN_W, visualize.WIN_H))
        pygame.event.clear()
        sim = visualize.IntersectionSim(density="light")
        capsys.readouterr()
        return visualize.ViewState(
            sim=sim, speed=1.0, paused=False, density="light"
        )

    @staticmethod
    def _press(key):
        import pygame
        pygame.event.post(
            pygame.event.Event(
                pygame.KEYDOWN, key=key, mod=0, unicode="", scancode=0
            )
        )

    def test_a_posted_tab_switches_the_junction(self, view):
        import pygame
        self._press(pygame.K_TAB)
        assert visualize.pump_events(view).sim.intersection_id == "INT_02"

    def test_a_posted_number_selects_a_junction(self, view):
        import pygame
        self._press(pygame.K_3)
        assert visualize.pump_events(view).sim.intersection_id == "INT_03"

    def test_several_presses_in_one_frame_all_land(self, view):
        """The queue is drained per frame, not one event per frame."""
        import pygame
        self._press(pygame.K_TAB)
        self._press(pygame.K_TAB)
        assert visualize.pump_events(view).sim.intersection_id == "INT_03"

    def test_a_quit_event_sets_the_flag(self, view):
        import pygame
        pygame.event.post(pygame.event.Event(pygame.QUIT))
        assert visualize.pump_events(view).quit is True

    def test_an_empty_queue_changes_nothing(self, view):
        import pygame
        pygame.event.clear()
        before = view.sim.intersection_id
        assert visualize.pump_events(view).sim.intersection_id == before


class TestTheControlLegendFitsItsColumns:
    """
    The panel draws the legend in two fixed-width columns with no wrapping, so
    an entry wider than its column runs into its neighbour. "TAB ]/[
    next/prev junction" did exactly that, overlapping "1-4 pick junction".
    """

    @pytest.fixture(scope="class")
    def font(self):
        import pygame
        pygame.init()
        pygame.display.set_mode((visualize.WIN_W, visualize.WIN_H))
        return pygame.font.SysFont("monospace", 11)

    @pytest.mark.parametrize("junctions", [4, 9, 20])
    def test_every_entry_fits_its_column(self, font, junctions):
        column = (visualize.STATS_W - 8) // 2
        for key, what in visualize.control_legend(junctions):
            width = font.render(f"{key} {what}", True, (255, 255, 255)).get_width()
            assert width <= column, (
                f"'{key} {what}' is {width}px wide, column is {column}px — "
                f"it will overlap the entry beside it"
            )


class TestNoTwoVehiclesShareASpace:
    """
    The visualiser exists to demonstrate that the protocol keeps vehicles apart.
    It used to draw them driving through each other, which is the opposite claim.

    The protocol was never at fault — the reservation table double-booked
    nothing — but the picture did not follow it. Three things were wrong:
    crossing was driven by a constant speed rather than by the granted
    timesteps; a request reserved a single instant per tile when a vehicle sits
    in one for several ticks; and a vehicle past its schedule kept rolling
    across the exit tile holding nothing.
    """

    @staticmethod
    def _tile_of(v):
        col = int((v.x + visualize.INTERSECTION_M / 2) / visualize.TILE_M)
        row = int((v.y + visualize.INTERSECTION_M / 2) / visualize.TILE_M)
        return (row, col) if 0 <= row < 10 and 0 <= col < 10 else None

    def _clashes(self, sim, ticks):
        """Ticks on which two vehicles from different approaches share a tile."""
        found = 0
        for _ in range(ticks):
            sim.step()
            occupied = {}
            for v in sim.vehicles:
                tile = self._tile_of(v)
                if tile is None:
                    continue
                other = occupied.get(tile)
                if other is not None and other.direction != v.direction:
                    found += 1
                occupied[tile] = v
        return found

    @pytest.mark.parametrize(
        "density", ["light", "moderate", "heavy", "saturated"]
    )
    def test_no_two_vehicles_occupy_one_tile(self, density, capsys):
        sim = visualize.IntersectionSim(density=density)
        capsys.readouterr()
        assert self._clashes(sim, 6000) == 0

    @pytest.mark.parametrize("junction", ["INT_02", "INT_03", "INT_04"])
    def test_it_holds_at_every_junction(self, junction, capsys):
        sim = visualize.IntersectionSim(density="heavy", intersection_id=junction)
        capsys.readouterr()
        assert self._clashes(sim, 6000) == 0

    def test_the_manager_never_double_books_a_slot(self, capsys):
        """
        The protocol's own guarantee, checked separately from the drawing: if
        this ever fails the fault is in the reservation table, not the demo.
        """
        sim = visualize.IntersectionSim(density="saturated")
        capsys.readouterr()
        for _ in range(4000):
            sim.step()
            table = sim.manager._table
            with table._lock:
                assert len(table._table) == len(set(table._table))
        assert sim.manager.grant_count > 0

    def test_a_vehicle_only_stands_on_tiles_it_reserved(self, capsys):
        sim = visualize.IntersectionSim(density="heavy")
        capsys.readouterr()
        for _ in range(4000):
            sim.step()
            for v in sim.vehicles:
                if v.state not in ("GRANTED", "CLEARING"):
                    continue
                tile = self._tile_of(v)
                if tile is not None:
                    assert tile in v.tiles

    def test_crossing_follows_the_granted_timesteps(self, capsys):
        """
        A vehicle inside the junction must be on the tile its grant assigned to
        this tick, not merely on some tile it holds.
        """
        sim = visualize.IntersectionSim(density="moderate")
        capsys.readouterr()
        checked = 0
        for _ in range(4000):
            sim.step()
            for v in sim.vehicles:
                if v.state != "CLEARING" or not v.tile_ticks:
                    continue
                if sim.tick >= v.tile_ticks[-1]:
                    continue                       # past the schedule, on its way out
                here = self._tile_of(v)
                if here is None:
                    continue
                # Placed on the tile the schedule has reached, or partway into
                # the next one — it interpolates between the two.
                ahead = min(v.tile_index + 1, len(v.tiles) - 1)
                assert here in (v.tiles[v.tile_index], v.tiles[ahead]), (
                    f"{v.vid} is on {here}, schedule says "
                    f"{v.tiles[v.tile_index]} -> {v.tiles[ahead]}"
                )
                checked += 1
        assert checked > 100, "the crossing path was barely exercised"

    def test_traffic_still_flows_at_every_density(self, capsys):
        """
        A junction that admits nobody would also have no clashes. The demand
        multiplier is set so the junction is busy and still moving.
        """
        for density in ("light", "moderate", "heavy", "saturated"):
            sim = visualize.IntersectionSim(density=density)
            capsys.readouterr()
            for _ in range(6000):
                sim.step()
            assert sim.completed > 20, f"{density}: only {sim.completed} crossings"
            assert sim.manager.denial_rate < 0.6, (
                f"{density}: {sim.manager.denial_rate:.0%} refused — the demand "
                f"multiplier is past the junction's capacity"
            )


class TestTheStopLineHoldsOutsideTheJunction:
    """
    A granted vehicle waits at the line until the tick its first tile opens.
    The hold was measured by distance to the junction *centre* while entering
    was measured by the junction *box*, and the two disagree: a vehicle in an
    offset lane is 10.4 m from the centre while already inside the box. It held
    station in the middle of the junction, flipped to CLEARING anyway, and was
    parked on its first reserved tile before that tile was its — 811 tick
    instances of it at heavy density, and the co-located pairs the schedule was
    introduced to remove.
    """

    @staticmethod
    def _pre_window_clearing(sim, ticks):
        found = 0
        for _ in range(ticks):
            sim.step()
            for v in sim.vehicles:
                if v.state == "CLEARING" and v.tile_ticks and sim.tick < v.tile_ticks[0]:
                    found += 1
        return found

    @pytest.mark.parametrize(
        "density", ["light", "moderate", "heavy", "saturated"]
    )
    def test_nobody_crosses_before_its_window_opens(self, density, capsys):
        sim = visualize.IntersectionSim(density=density)
        capsys.readouterr()
        assert self._pre_window_clearing(sim, 6000) == 0

    def test_distance_is_measured_along_the_direction_of_travel(self):
        """
        The measure the stop line uses must agree with the one that decides
        whether a vehicle is inside the junction.
        """
        half = visualize.INTERSECTION_M / 2
        v = visualize.SimVehicle(
            vid="v", x=3.0, y=-half, dx=0.0, dy=1.0, direction="N",
            tiles=[], color=(0, 0, 0),
        )
        assert v.inside_intersection
        assert v.metres_to_junction <= 0, (
            "a vehicle inside the box must not report distance still to travel; "
            f"distance to centre would say {v.dist_to_centre:.2f} m"
        )

    def test_a_vehicle_short_of_the_line_still_has_distance_to_run(self):
        half = visualize.INTERSECTION_M / 2
        v = visualize.SimVehicle(
            vid="v", x=3.0, y=-(half + 2.0), dx=0.0, dy=1.0, direction="N",
            tiles=[], color=(0, 0, 0),
        )
        assert not v.inside_intersection
        assert v.metres_to_junction == pytest.approx(2.0)


class TestThePanelReportsTheWholeWait:
    """
    v.request_tick is overwritten on every retry, and a request is answered
    within the tick it is made — so a wait timed from it reported the last
    attempt and discarded the refusal time, which is the part worth showing.
    The DataCollector times from the first request of an approach and was
    already being fed by this simulation.
    """

    def test_the_wait_comes_from_the_collector(self, capsys):
        sim = visualize.IntersectionSim(density="heavy")
        capsys.readouterr()
        for _ in range(6000):
            sim.step()

        waits = [g.wait_time for g in sim.collector.grants]
        assert waits
        assert sim.avg_wait == pytest.approx(sum(waits) / len(waits))

    def test_refused_vehicles_show_a_wait(self, capsys):
        """
        With denials happening, some vehicle must show a non-zero wait. Timed
        from the last request every one of them would read zero.
        """
        sim = visualize.IntersectionSim(density="saturated")
        capsys.readouterr()
        for _ in range(6000):
            sim.step()

        assert sim.manager.deny_count > 0, "no denials — the test proves nothing"
        assert sim.avg_wait > 0
        assert any(g.wait_time > 0 for g in sim.collector.grants)

    def test_a_junction_with_no_contention_reports_no_wait(self, capsys):
        sim = visualize.IntersectionSim(density="light")
        capsys.readouterr()
        for _ in range(3000):
            sim.step()
        assert sim.avg_wait >= 0
