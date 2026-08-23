#!/usr/bin/env python3
"""Independent deterministic oracle used only by the P1-00 binding fixture."""

from __future__ import annotations

from typing import Any


def evaluate(scenario: dict[str, Any]) -> dict[str, Any]:
    stimulus = scenario.get("stimulus", {})
    sequence = stimulus.get("sequence")
    accepted = type(sequence) is int and sequence == 1 and stimulus.get("payload") == "binding-smoke"
    return {
        "accepted": accepted,
        "observed_sequence": sequence if isinstance(sequence, int) else -1,
        "result_code": "MATCH" if accepted else "MISMATCH",
    }
