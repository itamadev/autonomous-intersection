from __future__ import annotations
from typing import Any, Callable, Dict, Optional
from src.agents.intersection.intersection_manager import IntersectionManager
from src.agents.intersection.i_scheduling_policy import ISchedulingPolicy
from src.agents.intersection.policies.fifo_policy import FIFOPolicy
from src.network.topology_loader import make_topology_loader
from src.network.router import IntersectionRouter
from src.network.intersection_network import IntersectionNetwork


class IntersectionNetworkFactory:
    """
    Assembles a complete IntersectionNetwork from configuration.

    Construction sequence:
      1. Load topology (via ITopologyLoader strategy)
      2. Create one IntersectionManager per topology node
      3. Create IntersectionRouter
      4. Assemble and validate IntersectionNetwork

    policy_factory is a callable (class or lambda) rather than a policy instance
    so each IntersectionManager gets an independent policy object. Sharing a single
    instance would cause state bleed if policies ever become stateful.
    """

    @staticmethod
    def build(
        policy_factory: Optional[Callable[[], ISchedulingPolicy]] = None,
        net_file: Optional[str] = None,
        network_config: Optional[Dict[str, Any]] = None,
    ) -> IntersectionNetwork:
        """
        Build a complete IntersectionNetwork.

        Args:
            policy_factory: Callable that returns an ISchedulingPolicy instance.
                            Defaults to FIFOPolicy. Called once per intersection.
            net_file:       Path to a SUMO .net.xml to read the topology from,
                            or None to build the mock ring from network_config.
            network_config: The ``network`` section from simulation_config.yaml, or None.

        Returns:
            Fully configured IntersectionNetwork ready for simulation.
        """
        if policy_factory is None:
            policy_factory = FIFOPolicy

        loader = make_topology_loader(
            net_file=net_file,
            network_config=network_config,
        )
        topology = loader.load()

        managers: Dict[str, IntersectionManager] = {
            intersection_id: IntersectionManager(
                intersection_id=intersection_id,
                policy=policy_factory(),
            )
            for intersection_id in topology.nodes
        }

        router = IntersectionRouter(topology)

        return IntersectionNetwork(
            topology=topology,
            managers=managers,
            router=router,
        )
