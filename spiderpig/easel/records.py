"""Numeric checks share a single pass criterion in the CLI, the CSV and the tests."""

from __future__ import annotations

import operator
from dataclasses import dataclass
from typing import Any

from spiderpig.fork_thin import ALLOW

ACCEPTED = {
    "bay": "The usual decanter clears on axis. A rectangular receiver must move forward.",
    "folded_aim": "45 L is the target. The hard storage limit is 70 L.",
    "pieces": "Doubled plies and pinion flanges take the assembled count above 30.",
    "price": "The four-sheet cut and hardware cost more than the target.",
}
COMPARE = {
    ">=": operator.ge,
    ">": operator.gt,
    "<=": operator.le,
    "<": operator.lt,
    "=": operator.eq,
}
MIN_FACTOR = 1.4


@dataclass(frozen=True)
class Check:
    name: str
    value: float
    relation: str
    limit: float
    unit: str
    case: str

    @property
    def passed(self) -> bool:
        return bool(COMPARE[self.relation](self.value, self.limit))

    @property
    def accepted(self) -> str:
        return "" if self.passed else ACCEPTED.get(self.name, "")

    @property
    def failed(self) -> bool:
        return not self.passed and not self.accepted


class Results(list[Check]):
    """Keep every stress case, including sustained checks on the same cut."""

    def rule(
        self, name: str, value: float, relation: str, limit: float, unit: str, case: str
    ) -> None:
        self.append(Check(name, float(value), relation, float(limit), unit, case))

    def stress(self, part: str, mode: str, stress: float, kind: str, case: str = "jam") -> None:
        capacity = ALLOW["jam" if case == "jam" else "work"][kind]
        self.factor(part, mode, stress, capacity, case)

    def factor(
        self, part: str, mode: str, demand: float, capacity: float, case: str = "jam"
    ) -> None:
        self.rule(
            f"{part} / {mode}",
            capacity / max(demand, 1e-9),
            ">=",
            MIN_FACTOR,
            "SF",
            f"{case} ({demand:.3f} of {capacity:g})",
        )


def resolve(design: Any = None) -> Any:
    if design is None:
        from . import design
    return design
