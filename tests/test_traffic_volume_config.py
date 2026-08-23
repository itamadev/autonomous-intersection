"""
Unit tests for TrafficVolumeConfig — real-world traffic count calibration.
Pure Python; no simulator required.
"""
from __future__ import annotations
import pytest
from src.config.config_error import ConfigError
from src.state.hourly_volume import HourlyVolume
from src.state.traffic_volume_config import TrafficVolumeConfig

REAL_CSV = "config/traffic_volume.csv"


@pytest.fixture
def csv_file(tmp_path):
    path = tmp_path / "volumes.csv"
    path.write_text(
        "hour,vehicles_per_hour\n"
        "0,80\n"
        "8,900\n"
        "17,1050\n"
    )
    return path


class TestLoading:
    def test_loads_every_row(self, csv_file):
        assert len(TrafficVolumeConfig.from_csv(csv_file).volumes) == 3

    def test_parses_hours_and_counts_as_integers(self, csv_file):
        first = TrafficVolumeConfig.from_csv(csv_file).volumes[0]
        assert (first.hour, first.vehicles_per_hour) == (0, 80)

    def test_missing_file_is_reported_clearly(self, tmp_path):
        """
        A ConfigError rather than a bare FileNotFoundError: every configured
        path that goes missing now reports the same way, naming the setting to
        correct and the directory paths are resolved from.
        """
        with pytest.raises(ConfigError, match="Traffic volume data not found"):
            TrafficVolumeConfig.from_csv(tmp_path / "absent.csv")

    def test_the_message_names_the_setting_to_correct(self, tmp_path):
        with pytest.raises(ConfigError, match="traffic_volume_csv"):
            TrafficVolumeConfig.from_csv(tmp_path / "absent.csv")

    def test_accepts_a_string_path(self, csv_file):
        assert TrafficVolumeConfig.from_csv(str(csv_file)).volumes


class TestSpawnRate:
    def test_converts_hourly_count_to_vehicles_per_second(self, csv_file):
        config = TrafficVolumeConfig.from_csv(csv_file)
        assert config.spawn_rate_at(8) == pytest.approx(900 / 3600.0)

    def test_unknown_hour_is_rejected_rather_than_guessed(self, csv_file):
        """Silently returning zero would look like an empty hour of traffic."""
        with pytest.raises(KeyError):
            TrafficVolumeConfig.from_csv(csv_file).spawn_rate_at(3)

    def test_hourly_volume_computes_its_own_rate(self):
        assert HourlyVolume(hour=1, vehicles_per_hour=3600).spawn_rate() == pytest.approx(1.0)


class TestPeakHour:
    def test_returns_the_busiest_hour(self, csv_file):
        assert TrafficVolumeConfig.from_csv(csv_file).peak_hour().hour == 17

    def test_peak_carries_its_count(self, csv_file):
        assert TrafficVolumeConfig.from_csv(csv_file).peak_hour().vehicles_per_hour == 1050


class TestShippedDataset:
    """The calibration data the KPI study actually cites."""

    def test_covers_a_full_day(self):
        assert len(TrafficVolumeConfig.from_csv(REAL_CSV).volumes) == 24

    def test_every_hour_is_addressable(self):
        config = TrafficVolumeConfig.from_csv(REAL_CSV)
        assert all(config.spawn_rate_at(h) > 0 for h in range(24))

    def test_peak_is_the_evening_rush(self):
        assert TrafficVolumeConfig.from_csv(REAL_CSV).peak_hour().hour == 17
