"""Explicit profiles for a trained policy and a calibrated physical hand."""

from dataclasses import dataclass
from pathlib import Path
import math
import re
from typing import Tuple
from xml.etree import ElementTree

from .joints import Axis, DEFAULT_BALL_GRASP, JOINT_NAMES, TRAIN_LOWER, TRAIN_UPPER, vector17
from .observations import ACTION_SCALE, PERIOD


def read_yaml(path):
    import yaml

    with Path(path).open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a YAML mapping")
    return data


def number(data, key, *, positive=False, default=None):
    value = data.get(key, default)
    if type(value) not in (int, float) or not math.isfinite(value) or positive and value <= 0:
        raise ValueError(f"{key} must be a finite{' positive' if positive else ''} number")
    return float(value)


def interval(data, key):
    values = data.get(key)
    if not isinstance(values, list) or len(values) != 2:
        raise ValueError(f"{key} must contain lower and upper limits")
    lower = number({"lower": values[0]}, "lower")
    upper = number({"upper": values[1]}, "upper")
    if lower >= upper:
        raise ValueError(f"{key} has reversed or empty limits")
    return lower, upper


def policy_config(path):
    data = read_yaml(path)
    expected = {
        "task": "HongKongHandHora", "actions": 17, "observations": 102,
        "history": [30, 34], "period_s": .05, "action_denominator": 24,
        "priv_info_dim": 9, "actor_units": [512, 256, 128], "priv_mlp_units": [256, 128, 8],
    }
    for key, value in expected.items():
        if data.get(key) != value:
            raise ValueError(f"unsupported policy {key}: expected {value}")
    joints = data.get("joints")
    if not isinstance(joints, list) or len(joints) != 17:
        raise ValueError("policy profile must define 17 joints")
    for i, row in enumerate(joints):
        if (row.get("id"), row.get("name"), row.get("lower"), row.get("upper")) != (
                i, JOINT_NAMES[i], TRAIN_LOWER[i], TRAIN_UPPER[i]):
            raise ValueError(f"training joint {i} does not match the policy")
    digest = data.get("checkpoint_sha256")
    if digest is not None and (not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest)):
        raise ValueError("checkpoint_sha256 must be a lowercase SHA-256 digest")
    return data


@dataclass(frozen=True)
class Hardware:
    axes: Tuple[Axis, ...]
    pregrasp: Tuple[float, ...]
    voltage: Tuple[float, float]
    temperature: Tuple[float, float]
    tx_delay: float
    write_timeout: float
    response_timeout: float
    reply_lifetime: float
    feedback_age: float
    feedback_span: float
    tick_lateness: float
    settle_tolerance: float
    settle_frames: int
    prepare_timeout: float
    max_run_seconds: float
    startup_feedback_timeout: float = .30
    policy_feedback_mode: str = "echo"


def port_config(data, override=None):
    port = override or data.get("port")
    if not isinstance(port, str) or not port.startswith("/dev/"):
        raise ValueError("provide an explicit Linux CDC device under /dev")
    return port


def identify_port(data, port):
    serial_number = data.get("usb_serial")
    if serial_number is not None:
        import os
        from serial.tools.list_ports import comports

        matches = [item for item in comports() if os.path.realpath(item.device) == os.path.realpath(port)]
        if len(matches) != 1 or matches[0].serial_number != serial_number:
            raise ValueError("CDC device USB serial number does not match profile")


def urdf_limits(path):
    limits = {}
    for joint in ElementTree.parse(path).getroot().findall("joint"):
        name = joint.get("name")
        if name not in JOINT_NAMES:
            continue
        limit = joint.find("limit")
        if name in limits or joint.get("type") != "revolute" or limit is None:
            raise ValueError(f"URDF joint {name} must be a unique revolute joint with limits")
        try:
            lower, upper, speed = (float(limit.get(key)) for key in ("lower", "upper", "velocity"))
        except (TypeError, ValueError) as exc:
            raise ValueError(f"URDF joint {name} needs lower, upper and velocity limits") from exc
        if not all(map(math.isfinite, (lower, upper, speed))) or lower >= upper or speed <= 0:
            raise ValueError(f"invalid URDF limits for joint {name}")
        limits[name] = (lower, upper, speed)
    if len(limits) != len(JOINT_NAMES):
        raise ValueError("URDF must define limits for all 17 policy joints")
    return limits


def hardware_axes(data, limits):
    rows = data.get("axes", [])
    if not isinstance(rows, list):
        raise ValueError("axes must be a list of overrides keyed by motor ID")
    overrides = {}
    for row in rows:
        i = row.get("id") if isinstance(row, dict) else None
        if (type(i) is not int or i not in range(17) or i in overrides
                or row.get("name", JOINT_NAMES[i]) != JOINT_NAMES[i]):
            raise ValueError(f"invalid, mismatched or repeated hardware joint ID {i}")
        overrides[i] = row
    if not limits and len(overrides) != 17:
        raise ValueError("provide urdf_path or explicit configuration for all 17 axes")

    feedback_margin = number(data, "feedback_limit_margin_rad", default=0.)
    if feedback_margin < 0:
        raise ValueError("feedback_limit_margin_rad must be nonnegative")
    mapping = {}
    if data.get("joint_degrees_verified") is True:
        mapping = dict(rx_scale_rad_per_deg=math.pi / 180, rx_offset_rad=0.,
                       tx_scale_deg_per_rad=180 / math.pi, tx_offset_deg=0., rx_turns=0)

    axes = []
    for i, name in enumerate(JOINT_NAMES):
        axis_defaults = {}
        if limits:
            lower, upper, speed = limits[name]
            axis_defaults = dict(working_limits_rad=[lower, upper], max_speed_rad_s=speed)
        row = {**axis_defaults, **mapping, **overrides.get(i, {})}
        lo, hi = interval(row, "working_limits_rad")
        max_speed = number(row, "max_speed_rad_s", positive=True)
        if limits and (lo < lower or hi > upper or max_speed > speed):
            raise ValueError(f"joint {i} overrides must stay within URDF limits")
        if max(lo, TRAIN_LOWER[i]) >= min(hi, TRAIN_UPPER[i]):
            raise ValueError(f"joint {i} has no overlap with training limits")

        if not all(row.get(key) is not None for key in (
                "rx_scale_rad_per_deg", "rx_offset_rad", "tx_scale_deg_per_rad", "tx_offset_deg", "rx_turns")):
            raise ValueError(f"joint {i}: confirm joint_degrees_verified or provide explicit RX/TX mapping")
        rx = number(row, "rx_scale_rad_per_deg")
        tx = number(row, "tx_scale_deg_per_rad")
        turns = row.get("rx_turns")
        if not rx or not tx or type(turns) is not int:
            raise ValueError(f"joint {i} requires nonzero RX/TX scales and an initial RX turn")
        axes.append(Axis(
            rx, number(row, "rx_offset_rad"), tx, number(row, "tx_offset_deg"),
            lo, hi, max_speed,
            number(row, "max_step_rad", positive=True, default=data.get("max_step_rad", ACTION_SCALE)),
            number(row, "max_tracking_rad", positive=True, default=data.get("max_tracking_rad")), turns,
            feedback_margin=feedback_margin,
        ))
    return tuple(axes)


def hardware_config(data, *, profile_path=None):
    policy_feedback_mode = data.get("policy_feedback_mode", "echo")
    if policy_feedback_mode not in ("echo", "telemetry"):
        raise ValueError("policy_feedback_mode must be echo or telemetry")
    if policy_feedback_mode == "echo" and data.get("sequence_echo_verified") is not True:
        raise ValueError("echo mode requires sequence_echo_verified on the bench")
    for key in ("watchdog_verified", "broadcast_stop_verified", "enable_hold_behavior_verified"):
        if data.get(key) is not True:
            raise ValueError(f"armed operation requires {key} to be verified on the bench")
    urdf_path = data.get("urdf_path")
    limits = {}
    if urdf_path is not None:
        if not isinstance(urdf_path, str) or not urdf_path.strip():
            raise ValueError("urdf_path must be a nonempty path")
        path = Path(urdf_path)
        if not path.is_absolute():
            if profile_path is None:
                raise ValueError("relative urdf_path requires the hardware profile path")
            path = Path(profile_path).parent / path
        limits = urdf_limits(path)
    axes = hardware_axes(data, limits)
    configured_grasp = data.get("pregrasp_rad")
    pregrasp = vector17(DEFAULT_BALL_GRASP if configured_grasp is None else configured_grasp)
    if not all(max(axis.lower, lo) <= q <= min(axis.upper, hi)
               for q, axis, lo, hi in zip(pregrasp, axes, TRAIN_LOWER, TRAIN_UPPER)):
        raise ValueError("pregrasp must be inside the intersection of hardware and training limits")
    settle_frames = data.get("settle_frames", 3)
    if type(settle_frames) is not int or settle_frames < 2:
        raise ValueError("settle_frames must be an integer of at least two")
    reply_lifetime = number(data, "max_reply_lifetime_s", positive=True)
    response_timeout = number(data, "response_timeout_s", positive=True, default=min(.045, reply_lifetime))
    write_timeout = number(data, "write_timeout_s", positive=True, default=min(.020, response_timeout))
    if not write_timeout <= response_timeout <= reply_lifetime:
        raise ValueError("require write_timeout <= response_timeout <= max_reply_lifetime")
    return Hardware(
        axes, pregrasp, interval(data, "voltage_range_v"), interval(data, "temperature_range_c"),
        number(data, "motor_slot_s", positive=True, default=.003), write_timeout, response_timeout, reply_lifetime,
        number(data, "max_feedback_age_s", positive=True, default=2 * PERIOD),
        number(data, "max_axis_span_s", positive=True, default=2 * PERIOD),
        number(data, "max_tick_lateness_s", positive=True, default=.010),
        number(data, "settle_tolerance_rad", positive=True, default=.1),
        settle_frames, number(data, "prepare_timeout_s", positive=True, default=5.),
        number(data, "max_run_seconds", positive=True, default=5.),
        startup_feedback_timeout=number(data, "startup_feedback_timeout_s", positive=True, default=.30),
        policy_feedback_mode=policy_feedback_mode,
    )
