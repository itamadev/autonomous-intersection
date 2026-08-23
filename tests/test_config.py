"""
Tests for configuration loading and validation.

A configuration file is edited by hand, so the important behaviour is not that
a good file loads — it is that a bad one fails immediately, names the offending
key, and reports every problem at once.
"""
from __future__ import annotations

import os
import re

import pytest

from src.config.config_error import ConfigError
from src.config.required_file import (
    NET_FILE_REMEDY,
    SUMO_CONFIG_REMEDY,
    require_file,
)
from src.config.simulation_config import SimulationConfig

REAL_CONFIG = "config/simulation_config.yaml"


class TestLoading:
    def test_the_shipped_config_is_valid(self):
        assert SimulationConfig.load(REAL_CONFIG).tick_rate > 0

    def test_defaults_need_no_file(self):
        config = SimulationConfig.defaults()
        assert config.tick_rate == 20
        assert config.tile_rows == 10

    def test_empty_mapping_is_valid(self):
        """An empty file means 'use the defaults', not 'fail'."""
        assert SimulationConfig({}).tick_rate == 20

    def test_missing_file_names_the_path(self):
        with pytest.raises(ConfigError) as exc:
            SimulationConfig.load("config/does_not_exist.yaml")
        assert "does_not_exist.yaml" in str(exc.value)

    def test_file_that_is_not_a_mapping_is_rejected(self, tmp_path):
        path = tmp_path / "list.yaml"
        path.write_text("- one\n- two\n")
        with pytest.raises(ConfigError, match="mapping"):
            SimulationConfig.load(path)

    def test_unparseable_yaml_is_reported_as_such(self, tmp_path):
        path = tmp_path / "broken.yaml"
        path.write_text("simulation: {tick_rate: [unclosed\n")
        with pytest.raises(ConfigError, match="valid YAML"):
            SimulationConfig.load(path)


class TestTypeValidation:
    def test_text_where_a_number_belongs(self):
        with pytest.raises(ConfigError, match="tick_rate"):
            SimulationConfig({"simulation": {"tick_rate": "twenty"}})

    def test_a_boolean_is_not_a_number(self):
        """`tick_rate: true` is a mistake, not the integer 1."""
        with pytest.raises(ConfigError, match="whole number"):
            SimulationConfig({"simulation": {"tick_rate": True}})

    def test_number_where_text_belongs(self):
        with pytest.raises(ConfigError, match="net_file"):
            SimulationConfig({"sumo": {"net_file": 42}})

    def test_text_where_a_flag_belongs(self):
        with pytest.raises(ConfigError, match="true or false"):
            SimulationConfig({"sumo": {"gui": "yes"}})

    def test_section_that_is_not_a_mapping(self):
        with pytest.raises(ConfigError, match="must be a mapping"):
            SimulationConfig({"tile_grid": [10, 10]})

    def test_float_is_accepted_where_a_number_belongs(self):
        assert SimulationConfig({"tile_grid": {"tile_size_m": 2.2}}).tile_size_m == 2.2


class TestValueValidation:
    def test_zero_tick_rate_is_rejected(self):
        """
        Regression: a zero tick rate reached the tick loop and surfaced as a
        ZeroDivisionError with no indication of which setting caused it.
        """
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"simulation": {"tick_rate": 0}})

    def test_negative_dimensions_are_rejected(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"tile_grid": {"rows": -5}})

    def test_zero_tile_size_is_rejected(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"tile_grid": {"tile_size_m": 0}})

    def test_zero_duration_is_rejected(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"scenario": {"duration_seconds": 0}})

    def test_negative_speed_is_rejected(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"vehicle": {"default_speed_ms": -1.0}})


class TestUnknownKeys:
    def test_a_typo_is_reported_rather_than_ignored(self):
        """
        The worst outcome for a mistyped key is silence: the run uses a default
        while the author believes their setting took effect.
        """
        with pytest.raises(ConfigError, match="unknown top-level section"):
            SimulationConfig({"tile_gird": {"rows": 10}})

    def test_a_near_miss_suggests_the_intended_key(self):
        with pytest.raises(ConfigError, match="did you mean 'tile_grid'"):
            SimulationConfig({"tile_gird": {"rows": 10}})

    def test_every_shipped_section_is_recognised(self):
        SimulationConfig.load(REAL_CONFIG)   # must not raise


class TestNetworkSection:
    def test_valid_network_is_accepted(self):
        SimulationConfig({"network": {
            "intersections": [{"id": "A", "x": 0, "y": 0}],
            "roads": [{"from": "A", "to": "A", "length_m": 10.0}],
        }})

    def test_network_must_be_a_mapping(self):
        with pytest.raises(ConfigError, match="'network' must be a mapping"):
            SimulationConfig({"network": [1, 2, 3]})

    def test_road_referring_to_an_unknown_intersection(self):
        with pytest.raises(ConfigError, match="unknown intersection 'GHOST'"):
            SimulationConfig({"network": {
                "intersections": [{"id": "A", "x": 0, "y": 0}],
                "roads": [{"from": "A", "to": "GHOST", "length_m": 10.0}],
            }})

    def test_duplicate_intersection_ids_are_rejected(self):
        with pytest.raises(ConfigError, match="duplicates"):
            SimulationConfig({"network": {
                "intersections": [{"id": "A", "x": 0, "y": 0},
                                  {"id": "A", "x": 1, "y": 1}],
            }})

    def test_road_without_a_length_is_rejected(self):
        with pytest.raises(ConfigError, match="length_m' is required"):
            SimulationConfig({"network": {
                "intersections": [{"id": "A", "x": 0, "y": 0}],
                "roads": [{"from": "A", "to": "A"}],
            }})

    def test_negative_road_length_is_rejected(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"network": {
                "intersections": [{"id": "A", "x": 0, "y": 0}],
                "roads": [{"from": "A", "to": "A", "length_m": -5}],
            }})

    def test_intersection_without_an_id_is_rejected(self):
        with pytest.raises(ConfigError, match="non-empty name"):
            SimulationConfig({"network": {"intersections": [{"x": 0, "y": 0}]}})

    def test_non_numeric_coordinate_is_rejected(self):
        with pytest.raises(ConfigError, match=r"\.x' must be a number"):
            SimulationConfig({"network": {
                "intersections": [{"id": "A", "x": "left", "y": 0}]}})


class TestErrorReporting:
    def test_every_problem_is_reported_at_once(self):
        """
        Reporting one problem per run turns a single fix into several rounds of
        trial and error.
        """
        with pytest.raises(ConfigError) as exc:
            SimulationConfig({
                "simulation": {"tick_rate": 0},
                "tile_grid": {"rows": "ten"},
                "sumo": {"gui": "yes"},
            })
        assert len(exc.value.problems) == 3

    def test_the_message_lists_each_problem(self):
        with pytest.raises(ConfigError) as exc:
            SimulationConfig({"simulation": {"tick_rate": 0},
                              "tile_grid": {"rows": "ten"}})
        text = str(exc.value)
        assert "tick_rate" in text and "rows" in text

    def test_the_path_appears_when_known(self, tmp_path):
        path = tmp_path / "bad.yaml"
        path.write_text("simulation:\n  tick_rate: 0\n")
        with pytest.raises(ConfigError, match="bad.yaml"):
            SimulationConfig.load(path)


class TestAccessors:
    def test_values_come_from_the_file(self):
        config = SimulationConfig({
            "simulation": {"tick_rate": 50},
            "tile_grid": {"rows": 4, "cols": 6, "tile_size_m": 3.0},
            "scenario": {"duration_seconds": 42},
            "sumo": {"gui": True, "net_file": "x.net.xml"},
            "traffic_volume_csv": "data.csv",
        })
        assert config.tick_rate == 50
        assert (config.tile_rows, config.tile_cols) == (4, 6)
        assert config.tile_size_m == 3.0
        assert config.scenario_duration_s == 42
        assert config.sumo_gui is True
        assert config.sumo_net_file == "x.net.xml"
        assert config.traffic_volume_csv == "data.csv"

    def test_tick_duration_is_the_inverse_of_the_rate(self):
        assert SimulationConfig({"simulation": {"tick_rate": 25}}).tick_duration == 0.04

    def test_absent_settings_fall_back_to_defaults(self):
        config = SimulationConfig({"simulation": {"tick_rate": 50}})
        assert config.tile_rows == 10          # untouched section
        assert config.tick_rate == 50          # the one that was set

    def test_network_section_is_none_when_absent(self):
        assert SimulationConfig({}).network_section is None


class TestOverrides:
    def test_override_replaces_a_setting(self):
        config = SimulationConfig({"scenario": {"duration_seconds": 300}})
        assert config.override(scenario_duration_s=60).scenario_duration_s == 60

    def test_override_leaves_the_original_untouched(self):
        config = SimulationConfig({"scenario": {"duration_seconds": 300}})
        config.override(scenario_duration_s=60)
        assert config.scenario_duration_s == 300

    def test_an_override_is_validated_like_a_file_value(self):
        """`--duration 0` has to fail exactly as `duration_seconds: 0` does."""
        config = SimulationConfig.defaults()
        with pytest.raises(ConfigError, match="greater than 0"):
            config.override(scenario_duration_s=0)

    def test_gui_override(self):
        assert SimulationConfig.defaults().override(sumo_gui=True).sumo_gui is True


class TestSchedulingPolicy:
    def test_the_shipped_policy_is_supported(self):
        assert SimulationConfig.load(REAL_CONFIG).scheduling_policy == "fifo"

    def test_the_priority_policy_is_supported(self):
        assert SimulationConfig(
            {"scheduling": {"policy": "priority"}}
        ).scheduling_policy == "priority"

    def test_an_unknown_policy_is_rejected(self):
        """
        Naming a policy that does not exist has to fail loudly rather than
        silently fall back to FIFO and report the results as that policy's.
        """
        with pytest.raises(ConfigError, match="not implemented"):
            SimulationConfig({"scheduling": {"policy": "round_robin"}})

    def test_the_error_lists_what_is_supported(self):
        with pytest.raises(ConfigError, match="Supported: fifo, priority"):
            SimulationConfig({"scheduling": {"policy": "round_robin"}})

    def test_case_is_ignored(self):
        assert SimulationConfig({"scheduling": {"policy": "FIFO"}}).scheduling_policy == "fifo"


class TestDensityLevels:
    def test_defaults_match_the_documented_sweep(self):
        rates = SimulationConfig.defaults().density_spawn_rates
        assert {k: round(v * 3600) for k, v in rates.items()} == {
            "light": 200, "moderate": 500, "heavy": 900, "saturated": 1200,
        }

    def test_a_configured_level_overrides_the_default(self):
        rates = SimulationConfig({"scenario": {"densities": {"heavy": 1500}}}).density_spawn_rates
        assert round(rates["heavy"] * 3600) == 1500
        assert round(rates["light"] * 3600) == 200      # untouched

    def test_rates_are_per_second(self):
        rates = SimulationConfig({"scenario": {"densities": {"light": 3600}}}).density_spawn_rates
        assert rates["light"] == pytest.approx(1.0)

    def test_an_unknown_level_is_rejected(self):
        """The sweep runs a fixed set, so an unknown name would never be run."""
        with pytest.raises(ConfigError, match="not a known level"):
            SimulationConfig({"scenario": {"densities": {"lite": 100}}})

    def test_a_negative_demand_is_rejected(self):
        with pytest.raises(ConfigError, match="greater than 0"):
            SimulationConfig({"scenario": {"densities": {"light": -5}}})

    def test_densities_must_be_a_mapping(self):
        with pytest.raises(ConfigError, match="must be a mapping"):
            SimulationConfig({"scenario": {"densities": [200, 500]}})


class TestMissingFilesAreReportedClearly:
    """
    A mistyped or unbuilt path used to surface far from its cause: sumolib hands
    the path to urllib, which fails with "unknown url type" and twenty frames of
    traceback naming neither the setting nor the file. On a fresh machine, where
    the network has simply never been built, that was the first thing a new user
    would see.
    """

    def test_a_missing_file_names_the_path(self):
        with pytest.raises(ConfigError, match="nope.net.xml"):
            require_file("nope.net.xml", "SUMO network", NET_FILE_REMEDY)

    def test_the_message_says_what_the_file_was(self):
        with pytest.raises(ConfigError, match="SUMO network not found"):
            require_file("nope.net.xml", "SUMO network", NET_FILE_REMEDY)

    def test_the_message_says_what_to_do_about_it(self):
        with pytest.raises(ConfigError, match="build_network.sh"):
            require_file("nope.net.xml", "SUMO network", NET_FILE_REMEDY)

    def test_the_remedy_survives_a_typo_in_the_extension(self):
        """
        Regression: the remedy was once chosen by matching the file extension,
        so a path mistyped as '.et.xml' fell through to generic advice — the
        reader who most needed the hint was the one who did not get it.
        """
        with pytest.raises(ConfigError, match="build_network.sh"):
            require_file("sumo/network.et.xml", "SUMO network", NET_FILE_REMEDY)

    def test_the_message_names_the_working_directory(self):
        """Relative paths are meaningless without it, and this project is run
        from its root — the likeliest cause of a path that looks correct."""
        with pytest.raises(ConfigError, match=re.escape(os.getcwd())):
            require_file("nope.sumocfg", "SUMO configuration", SUMO_CONFIG_REMEDY)

    def test_a_directory_is_not_a_file(self):
        with pytest.raises(ConfigError, match="is a directory"):
            require_file("config", "SUMO network", NET_FILE_REMEDY)

    def test_an_existing_file_is_returned_unchanged(self):
        assert require_file(REAL_CONFIG, "config", "x") == REAL_CONFIG

    def test_the_shipped_paths_all_exist(self):
        """The config as shipped must point at files that are really there."""
        config = SimulationConfig.load(REAL_CONFIG)
        for path, what in (
            (config.sumo_net_file, "SUMO network"),
            (config.sumo_config_file, "SUMO configuration"),
            (config.traffic_volume_csv, "Traffic volume data"),
        ):
            assert os.path.isfile(path), f"{what} missing: {path}"
