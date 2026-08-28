"""
Dimensions of the vehicle every part of the study plans for.

One definition, because these have to agree in four places at once: the
trajectory planner sweeps the body's width across the tiles, the SUMO driver
passes them into that sweep, the runner states them on every ReservationRequest,
and SUMO itself drives a vehicle of exactly this size. They were written out
separately in each, plus a fifth pair in simulation_driver.py that nothing read,
and nothing checked that the five agreed.

Matches the aim_vehicle and emergency_vehicle vTypes in sumo/routes.rou.xml. A
change here is a change to what the simulator is driving, so it belongs in both.
"""
from __future__ import annotations

DEFAULT_VEHICLE_LENGTH_M = 4.5
DEFAULT_VEHICLE_WIDTH_M = 2.0
