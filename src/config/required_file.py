"""Checking that a configured file is actually there before it is used."""
from __future__ import annotations

import os

from src.config.config_error import ConfigError

# Named once so the two call sites that need the same advice cannot drift apart.
NET_FILE_REMEDY = (
    "Build it with ./sumo/build_network.sh, or correct sumo.net_file in "
    "config/simulation_config.yaml."
)
SUMO_CONFIG_REMEDY = "Check sumo.config_file in config/simulation_config.yaml."
TRAFFIC_CSV_REMEDY = "Check traffic_volume_csv in config/simulation_config.yaml."


def require_file(path: str, description: str, remedy: str) -> str:
    """
    Return path, or raise ConfigError naming what is missing and how to fix it.

    Every one of these paths comes from a config file edited by hand, and a
    mistyped one used to surface far from its cause: sumolib hands an unreadable
    path to urllib, which fails with "unknown url type" and twenty frames of
    traceback naming neither the setting nor the file. On a machine where the
    network was simply never built, that is the first thing a new user sees.

    The remedy is passed in rather than guessed from the file extension. The
    guess was wrong in exactly the case that matters: a mistyped "network.et.xml"
    no longer ends in ".net.xml", so the reader who most needed the hint was the
    one who did not get it.

    Args:
        path:        The configured path to check.
        description: What the file is, for the message ("SUMO network").
        remedy:      What the reader should do about it.
    """
    if os.path.isfile(path):
        return path

    detail = (
        "the path exists but is a directory" if os.path.isdir(path) else "no such file"
    )
    raise ConfigError([
        f"{description} not found: '{path}' ({detail}). {remedy} "
        f"Relative paths are resolved from the current directory, which is "
        f"'{os.getcwd()}' — this project is run from its root."
    ])
