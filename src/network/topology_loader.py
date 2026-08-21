from __future__ import annotations
from abc import ABC, abstractmethod
from typing import Any, Dict, Optional
from src.network.topology import NetworkTopology


class ITopologyLoader(ABC):
    """
    Strategy interface for topology loading.

    Two concrete implementations:
      - MockTopologyLoader : loads from a Python dict / YAML section (CI, mock runs)
      - SumoNetworkLoader  : reads junctions and roads from a SUMO .net.xml

    Separating loaders (rather than a single if-branch) allows each to be tested
    in isolation and swapped without touching any caller.
    """

    @abstractmethod
    def load(self) -> NetworkTopology:
        """Build and return a fully populated NetworkTopology. Must be idempotent."""







def make_topology_loader(
    net_file: Optional[str] = None,
    network_config: Optional[Dict[str, Any]] = None,
) -> ITopologyLoader:
    """
    Return the appropriate loader for the run being configured.

    The presence of a SUMO network file — not the platform — is the signal:
    a live SUMO run passes one, a mock run does not. That keeps mock runs
    available everywhere, including on a machine with SUMO installed.

    Args:
        net_file:       Path to a SUMO .net.xml, or None for MockTopologyLoader.
        network_config: The ``network`` section of simulation_config.yaml, or None.
    """
    # Imported here rather than at module scope: both concrete loaders import
    # ITopologyLoader from this module, so a top-level import would be circular.
    from src.network.mock_topology_loader import MockTopologyLoader
    from src.network.sumo_network_loader import SumoNetworkLoader

    if net_file is not None:
        return SumoNetworkLoader(net_file)
    return MockTopologyLoader(config=network_config)
