"""Error type for invalid simulation configuration."""
from __future__ import annotations

from typing import List


class ConfigError(Exception):
    """
    Raised when simulation_config.yaml cannot be used as written.

    Carries every problem found, not just the first. A configuration file is
    edited by hand and usually has more than one mistake at a time; reporting
    them one run at a time turns a single fix into several rounds of trial and
    error.
    """

    def __init__(self, problems: List[str], path: str = "") -> None:
        self.problems = list(problems)
        self.path = path

        where = f" in {path}" if path else ""
        heading = (
            f"{len(self.problems)} problem(s) found{where}:"
            if len(self.problems) != 1
            else f"Problem{where}:"
        )
        super().__init__("\n".join([heading, *(f"  - {p}" for p in self.problems)]))
