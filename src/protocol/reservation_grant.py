from __future__ import annotations
from dataclasses import dataclass, field
from typing import List, Optional
from src.state.tile_time_pair import TileTimePair


def flat_speed_profile(
    speed: float,
    trajectory: List[TileTimePair],
    arrival_timestep: Optional[int] = None,
) -> List[float]:
    """
    A constant speed profile covering the ticks a trajectory spans.

    Sized by ticks, because that is the axis it is read on: the agent indexes it
    with ticks elapsed since the confirmed arrival. Sizing it by TileTimePair —
    one entry per tile per tick, which is what every policy did — made the list
    hundreds of entries long for a window of tens.

    Anchored at the arrival for the same reason. plan_from_path opens the window
    a tolerance *before* the predicted arrival, ten ticks at the shipped
    settings, so a profile starting at the trajectory's first tick put index 0 a
    tolerance early: the agent applied it at the arrival instead, and the last
    ten entries could never be reached. The mock planner has no leading padding,
    so the two planners disagreed with each other as well.

    Both are invisible while every entry is identical, and wrong the moment one
    is not — which is the stated purpose of the field.
    """
    if not trajectory:
        return [speed]
    first = min(pair.timestep for pair in trajectory)
    last = max(pair.timestep for pair in trajectory)
    if arrival_timestep is not None:
        first = max(first, arrival_timestep)
    return [speed] * max(1, last - first + 1)


@dataclass
class ReservationGrant:
    """
    Sent by IntersectionManager to VehicleAgent upon successful reservation.
    The vehicle must follow the confirmed speed profile precisely.
    """
    vehicle_id: str
    request_id: str
    confirmed_arrival_time: float       # simulation timestamp
    speed_profile: List[float]          # m/s per simulation tick until cleared
    reserved_tiles: List[TileTimePair]
    intersection_id: str = ""
    valid_until: Optional[float] = None
    """
    Simulation time at which this permission lapses, if the controller sets one.

    confirmed_arrival_time is the earliest moment the vehicle may enter, and
    every consumer reads it that way — the drivers hold a granted vehicle back
    until it arrives, and the speed profile is indexed from it. A controller
    that also wants to say *how long* the permission lasts states it here rather
    than by moving the arrival.

    A fixed signal needs both: a queue discharges together, so a vehicle held up
    behind others is still entitled to cross until its green ends. Overloading
    confirmed_arrival_time with that deadline parked every baseline vehicle
    outside the junction for a whole green phase, which went straight into the
    delay and throughput figures the study compares against.

    None means the grant carries no deadline of its own, and lateness is judged
    by the agent's tolerance around the confirmed arrival — the AIM case, where
    the arrival is predicted from the vehicle's own kinematics.
    """
    preempted_vehicle_ids: List[str] = field(default_factory=list)
    """
    Vehicles whose reservations must be released for this grant to hold.

    The policy decides who is displaced; the manager performs the release. A
    policy that mutated the table directly would break the contract that makes
    policies interchangeable and would leave the manager's grant bookkeeping
    inconsistent with the table it is supposed to describe.
    """
