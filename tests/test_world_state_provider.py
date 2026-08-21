"""
Unit tests for WorldStateProvider.

The central concern here is which fields survive a refresh. A VehicleState
mixes simulator-owned observations with protocol-owned status, and the two must
be treated differently for the mock and the live adapter to be interchangeable.
"""
from __future__ import annotations
import pytest
from src.sim_interface.i_sim_interface import ISimInterface
from src.sim_interface.sim_mock import SimMock
from src.sim_interface.world_state_provider import WorldStateProvider
from src.state.reservation_status import ReservationStatus
from src.state.vehicle_state import VehicleState


class SnapshotSim(SimMock):
    """
    A simulator that returns a *fresh* VehicleState object each tick, as
    SumoAdapter does when it rebuilds state from TraCI. SimMock alone hands back
    the same mutable objects, which would hide any loss of protocol state.
    """

    def get_all_vehicle_states(self):
        return [
            VehicleState(
                vehicle_id=s.vehicle_id, x=s.x, y=s.y, z=s.z,
                speed=s.speed, heading=s.heading, road_id=s.road_id,
            )
            for s in self._states.values()
        ]


@pytest.fixture
def sim():
    s = SnapshotSim()
    s.connect()
    s.set_mock_state(VehicleState("v1", x=1.0, y=2.0, z=0.0, speed=5.0,
                                  heading=0.0, road_id="W1_INT_01"))
    return s


@pytest.fixture
def provider(sim):
    return WorldStateProvider(sim)


class TestCaching:
    def test_get_before_refresh_raises(self, provider):
        with pytest.raises(KeyError):
            provider.get("v1")

    def test_refresh_populates_the_cache(self, provider):
        provider.refresh()
        assert provider.get("v1").vehicle_id == "v1"

    def test_all_returns_every_cached_vehicle(self, provider, sim):
        sim.set_mock_state(VehicleState("v2", x=0, y=0, z=0, speed=0, heading=0))
        provider.refresh()
        assert {s.vehicle_id for s in provider.all()} == {"v1", "v2"}

    def test_unknown_vehicle_raises(self, provider):
        provider.refresh()
        with pytest.raises(KeyError):
            provider.get("never_existed")

    def test_departed_vehicle_leaves_the_cache(self, provider, sim):
        provider.refresh()
        sim.destroy_vehicle("v1")
        provider.refresh()
        with pytest.raises(KeyError):
            provider.get("v1")


class TestProtocolStateSurvivesRefresh:
    """
    Regression: with a simulator that rebuilds state objects each tick, a
    refresh that copied only observations reset every vehicle to IDLE. Vehicles
    then re-requested a reservation they already held and were denied by their
    own grant, so nothing ever crossed an intersection.
    """

    def test_reservation_status_is_carried_over(self, provider):
        provider.refresh()
        provider.get("v1").reservation_status = ReservationStatus.GRANTED
        provider.refresh()
        assert provider.get("v1").reservation_status == ReservationStatus.GRANTED

    def test_request_id_is_carried_over(self, provider):
        provider.refresh()
        provider.get("v1").current_request_id = "req-7"
        provider.refresh()
        assert provider.get("v1").current_request_id == "req-7"

    def test_target_intersection_is_carried_over(self, provider):
        provider.refresh()
        provider.get("v1").target_intersection_id = "INT_02"
        provider.refresh()
        assert provider.get("v1").target_intersection_id == "INT_02"

    def test_late_arrival_delta_is_carried_over(self, provider):
        provider.refresh()
        provider.get("v1").late_arrival_delta = 0.25
        provider.refresh()
        assert provider.get("v1").late_arrival_delta == pytest.approx(0.25)

    def test_a_new_vehicle_starts_idle(self, provider, sim):
        provider.refresh()
        provider.get("v1").reservation_status = ReservationStatus.GRANTED
        sim.set_mock_state(VehicleState("v2", x=0, y=0, z=0, speed=0, heading=0))
        provider.refresh()
        assert provider.get("v2").reservation_status == ReservationStatus.IDLE


class TestObservationsAreRefreshed:
    def test_position_comes_from_the_simulator(self, provider, sim):
        provider.refresh()
        sim._states["v1"].x = 42.0
        provider.refresh()
        assert provider.get("v1").x == 42.0

    def test_road_comes_from_the_simulator(self, provider, sim):
        provider.refresh()
        sim._states["v1"].road_id = ":INT_01_13_0"
        provider.refresh()
        assert provider.get("v1").is_in_junction

    def test_stale_position_is_not_carried_over(self, provider, sim):
        provider.refresh()
        provider.get("v1").x = 999.0        # agent scribbles on its snapshot
        provider.refresh()
        assert provider.get("v1").x == 1.0  # simulator remains the authority


class TestSubstitutability:
    def test_mock_satisfies_the_interface(self):
        assert isinstance(SimMock(), ISimInterface)

    def test_simulation_time_is_delegated(self, provider, sim):
        sim.tick()
        assert provider.simulation_time() == sim.get_simulation_time()
