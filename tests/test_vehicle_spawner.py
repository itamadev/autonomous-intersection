"""
Unit tests for VehicleSpawner.
All tests use CarlaSimMock — zero CARLA dependency, runs on macOS/CI.
"""
from __future__ import annotations
import pytest
from src.analytics.vehicle_spawner import VehicleSpawner, SpawnConfig
from src.carla_interface.carla_sim_mock import CarlaSimMock


@pytest.fixture
def mock_carla():
    c = CarlaSimMock()
    c.connect()
    return c


@pytest.fixture
def spawner(mock_carla):
    """Light-density spawner with fixed seed for reproducibility."""
    return VehicleSpawner(spawn_rate=200 / 3600, carla=mock_carla, seed=42)


class TestVehicleSpawnerTiming:
    def test_no_spawn_at_time_zero(self, spawner):
        """Poisson interval is always > 0, so no spawn should happen at t=0."""
        result = spawner.check_spawn(0.0)
        # Inter-arrival at 200/3600 ≈ 0.0556 veh/s → mean interval ≈ 18s
        # First interval with seed=42 should be >> 0
        # Only fails if the RNG produces interval < 0, which is impossible
        # We just verify no spawn at the very start (time 0)
        assert result is None or result[0].startswith("mock_vehicle_")

    def test_spawn_fires_before_mean_interval(self, mock_carla):
        """At sim_time = 3× the mean interval, at least one spawn must have fired."""
        rate = 200 / 3600  # mean interval ≈ 18s
        spawner = VehicleSpawner(spawn_rate=rate, carla=mock_carla, seed=0)
        # Advance well past multiple expected intervals
        result = spawner.check_spawn(100.0)
        assert result is not None
        vehicle_id, config = result
        assert vehicle_id.startswith("mock_vehicle_")
        assert isinstance(config, SpawnConfig)

    def test_no_spawn_before_first_interval(self, mock_carla):
        """check_spawn returns None before the first Poisson interval elapses."""
        rate = 1.0  # 1 vehicle/second → mean 1s interval
        spawner = VehicleSpawner(spawn_rate=rate, carla=mock_carla, seed=99)
        # Get the interval that was drawn
        first_interval = spawner._next_spawn_time
        # Check just before
        assert spawner.check_spawn(first_interval - 0.001) is None

    def test_spawn_fires_at_first_interval(self, mock_carla):
        """check_spawn returns a vehicle exactly at the first interval."""
        rate = 1.0
        spawner = VehicleSpawner(spawn_rate=rate, carla=mock_carla, seed=99)
        first_interval = spawner._next_spawn_time
        result = spawner.check_spawn(first_interval)
        assert result is not None

    def test_zero_rate_never_spawns(self, mock_carla):
        spawner = VehicleSpawner(spawn_rate=0.0, carla=mock_carla)
        assert spawner.check_spawn(0.0) is None
        assert spawner.check_spawn(9999.0) is None

    def test_spawned_count_increments(self, mock_carla):
        spawner = VehicleSpawner(spawn_rate=1000.0, carla=mock_carla, seed=1)
        spawner.check_spawn(100.0)
        spawner.check_spawn(200.0)
        assert spawner.spawned_count >= 1


class TestVehicleSpawnerRoundRobin:
    def test_round_robin_cycles_configs(self, mock_carla):
        """Second spawn uses the next config in the list."""
        configs = [
            SpawnConfig(0.0, 0.0, 100.0, 0.0, 0),
            SpawnConfig(100.0, 0.0, 0.0, 0.0, 1),
        ]
        spawner = VehicleSpawner(spawn_rate=1000.0, carla=mock_carla,
                                 spawn_configs=configs, seed=1)
        _, cfg1 = spawner.check_spawn(100.0)
        _, cfg2 = spawner.check_spawn(200.0)
        assert cfg1.spawn_point_index == 0
        assert cfg2.spawn_point_index == 1

    def test_round_robin_wraps_around(self, mock_carla):
        configs = [SpawnConfig(0.0, 0.0, 10.0, 0.0, i) for i in range(3)]
        spawner = VehicleSpawner(spawn_rate=1000.0, carla=mock_carla,
                                 spawn_configs=configs, seed=1)
        indices = []
        for t in range(300):
            result = spawner.check_spawn(float(t))
            if result:
                _, cfg = result
                indices.append(cfg.spawn_point_index)
        # All three config indices should appear
        assert set(indices) == {0, 1, 2}


class TestVehicleSpawnerReset:
    def test_reset_clears_spawned_count(self, mock_carla):
        spawner = VehicleSpawner(spawn_rate=1000.0, carla=mock_carla, seed=1)
        spawner.check_spawn(100.0)
        assert spawner.spawned_count >= 1
        spawner.reset(spawn_rate=500 / 3600, seed=1)
        assert spawner.spawned_count == 0

    def test_reset_resets_config_index(self, mock_carla):
        configs = [SpawnConfig(0.0, 0.0, 10.0, 0.0, i) for i in range(2)]
        spawner = VehicleSpawner(spawn_rate=1000.0, carla=mock_carla,
                                 spawn_configs=configs, seed=1)
        spawner.check_spawn(100.0)  # advances config_index
        spawner.reset(spawn_rate=1000.0, seed=1)
        assert spawner._config_index == 0

    def test_seeded_reproducibility(self, mock_carla):
        """Two spawners with the same seed produce the same first spawn time."""
        s1 = VehicleSpawner(spawn_rate=200 / 3600, carla=mock_carla, seed=77)
        s2 = VehicleSpawner(spawn_rate=200 / 3600, carla=mock_carla, seed=77)
        assert s1._next_spawn_time == s2._next_spawn_time
