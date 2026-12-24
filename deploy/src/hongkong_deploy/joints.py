"""Training joint order and per-device RX/TX mapping."""

from dataclasses import dataclass
import math

JOINT_NAMES = (
    "thumb_cmc_fe_joint", "thumb_cmc_ro_joint", "thumb_mcp_fe_joint",
    "thumb_pip_fe_joint", "thumb_dip_fe_joint",
    "index_mcp_aa_joint", "index_mcp_fe_joint", "index_pip_fe_joint", "index_dip_fe_joint",
    "middle_mcp_aa_joint", "middle_mcp_fe_joint", "middle_pip_fe_joint", "middle_dip_fe_joint",
    "ring_mcp_aa_joint", "ring_mcp_fe_joint", "ring_pip_fe_joint", "ring_dip_fe_joint",
)
TRAIN_LOWER = (.1, 0., 0., 0., 0., -.7, 0., 0., 0., -.7, 0., 0., 0., -1.2, 0., 0., 0.)
TRAIN_UPPER = (1.5, 1.5, 1.5, 1.5, 1.5, 1.4, 1.5, 1.5, 1.5, .7, 1.5, 1.5, 1.5, .5, 1.5, 1.5, 1.5)
# HongKongHandHora.DEFAULT_BALL_GRASP, in policy joint order and radians.
DEFAULT_BALL_GRASP = (
    .85, .86, .78, .70, .50,
    .02, .86, 1.05, .60,
    0., .90, 1., .70,
    -.02, .91, 1., .65,
)


def vector17(values):
    values = tuple(values)
    if len(values) != 17 or not all(math.isfinite(value) for value in values):
        raise ValueError("expected 17 finite joint values")
    return values


@dataclass(frozen=True)
class Axis:
    rx_scale: float
    rx_offset: float
    tx_scale: float
    tx_offset: float
    lower: float
    upper: float
    max_speed: float
    max_step: float
    max_tracking: float
    rx_turns: int = 0
    feedback_margin: float = 0.

    @property
    def feedback_limits(self):
        return self.lower - self.feedback_margin, self.upper + self.feedback_margin

    def measure(self, degrees, previous=None):
        # A calibrated branch is required for the first sample of each session.
        turns = self.rx_turns
        if previous is not None:
            previous_degrees = (previous - self.rx_offset) / self.rx_scale
            turns = round((previous_degrees - degrees) / 360)
            if math.isclose(abs(degrees + turns * 360 - previous_degrees), 180., abs_tol=1e-9):
                raise ValueError("ambiguous half-turn in RX feedback")
        return self.rx_scale * (degrees + turns * 360) + self.rx_offset

    def command(self, radians):
        return self.tx_scale * radians + self.tx_offset
