"""B601 payload state and motion rejection shared by physical execution adapters."""

from dataclasses import dataclass, field
from math import pi

import numpy as np


HELD_POSITION_TOLERANCE_M = 0.017
HELD_YAW_TOLERANCE_DEG = 10


class PlanRejected(Exception):
    """A physical motion candidate could not be prepared or executed."""


def angle_error(actual, desired):
    return (actual - desired + pi) % (2 * pi) - pi


@dataclass(frozen=True)
class HeldObject:
    kind: str
    offset: np.ndarray
    rotation: np.ndarray
    yaw_delta: float


@dataclass(frozen=True)
class HeldPath:
    joints: tuple
    target: np.ndarray
    target_yaw: float
    release_opening_m: float


@dataclass(frozen=True)
class MotionStep:
    action: str
    object_id: str
    parameters: dict = field(default_factory=dict)


@dataclass(frozen=True)
class MotionOutcome:
    success: bool
    evidence: dict
