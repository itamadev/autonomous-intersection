from src.sim_interface.i_sim_interface import ISimInterface
from src.sim_interface.sim_mock import SimMock
from src.sim_interface.world_state_provider import WorldStateProvider

__all__ = ["ISimInterface", "SimMock", "WorldStateProvider", "get_sumo_adapter"]


def get_sumo_adapter():
    """
    Return the SumoAdapter class.

    Imported lazily rather than at module level so that importing this package —
    which every unit test does — never requires traci and sumolib to be present.
    """
    from src.sim_interface.sumo_adapter import SumoAdapter
    return SumoAdapter
