from .i_sim_interface import ISimInterface
from .sim_mock import SimMock
from .world_state_provider import WorldStateProvider

__all__ = ["ISimInterface", "SimMock", "WorldStateProvider", "get_sumo_adapter"]


def get_sumo_adapter():
    """
    Return the SumoAdapter class.

    Imported lazily rather than at module level so that importing this package —
    which every unit test does — never requires traci and sumolib to be present.
    """
    from .sumo_adapter import SumoAdapter
    return SumoAdapter
