"""Transport results for written commands and received motor status."""

from dataclasses import dataclass
from typing import Dict, Tuple

from .protocol import MotorResponse


@dataclass(frozen=True)
class Round:
    number: int
    sent_at: float
    written_at: float
    responses: Tuple[MotorResponse, ...]


@dataclass(frozen=True)
class WriteReceipt:
    number: int
    sent_at: float
    written_at: float
    motor_sent_at: Dict[int, float]
