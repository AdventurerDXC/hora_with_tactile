"""Construct candidate absolute targets; the caller commits after the exchange."""

from math import ceil, isfinite

from .joints import TRAIN_LOWER, TRAIN_UPPER, vector17
from .observations import ACTION_SCALE, PERIOD
from .protocol import Command


def step_limit(axis):
    return min(axis.max_step, axis.max_speed * PERIOD)


def initial_position_target(measured, axes):
    return tuple(min(axis.upper, max(axis.lower, q))
                 for q, axis in zip(vector17(measured), axes))


def policy_target(action, committed):
    action = vector17(action)
    committed = vector17(committed)
    return tuple(min(hi, max(lo, target + ACTION_SCALE * max(-1., min(1., move))))
                 for move, target, lo, hi in zip(action, committed, TRAIN_LOWER, TRAIN_UPPER))


def limit_target(candidate, committed, axes):
    result = []
    for goal, previous, axis in zip(vector17(candidate), vector17(committed), axes):
        if not axis.lower <= previous <= axis.upper:
            raise ValueError("committed target outside working limits")
        step = step_limit(axis)
        lower = max(axis.lower, previous - step)
        upper = min(axis.upper, previous + step)
        result.append(min(upper, max(lower, goal)))
    return tuple(result)


def pregrasp_trajectory(start, goal, axes, timeout):
    """Sample a synchronized quintic trajectory with zero endpoint velocity."""
    start, goal = vector17(start), vector17(goal)
    # The peak derivative of 10u^3 - 15u^4 + 6u^5 is 15/8.
    steps_needed = max(
        5.,
        max(1.875 * abs(q1 - q0) / step_limit(axis)
            for q0, q1, axis in zip(start, goal, axes)),
    )
    if not isfinite(steps_needed):
        raise ValueError("pregrasp trajectory duration is not finite")
    steps = ceil(steps_needed)
    if (steps + 1) * PERIOD > timeout:
        raise ValueError("pregrasp trajectory exceeds the available preparation time")

    def samples():
        for i in range(1, steps):
            u = i / steps
            blend = u**3 * (10. + u * (-15. + 6. * u))
            yield tuple(q0 + (q1 - q0) * blend for q0, q1 in zip(start, goal))
        yield goal

    return samples()


def positions(target, axes):
    commands = []
    for i, (axis, q) in enumerate(zip(axes, vector17(target))):
        if not axis.lower <= q <= axis.upper:
            raise ValueError(f"motor {i} position command outside working limits")
        commands.append((i, Command.POSITION, axis.command(q)))
    return tuple(commands)


def motor_commands(command):
    return tuple((i, command, 0.) for i in range(17))
