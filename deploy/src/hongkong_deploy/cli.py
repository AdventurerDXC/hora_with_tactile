"""Command-line entry points. Serial writes require an explicit operation."""

import argparse
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from select import select
import signal
import sys
import termios
from time import monotonic, sleep

from .config import hardware_config, identify_port, number, policy_config, port_config, read_yaml
from .protocol import StreamParser
from .recording import PositionRecorder, Recorder
from .runtime import calibrate_zero, disabled_probe, run_policy
from .transport import STOP_BROADCASTS, Transport, TransportError, serial_factory


def load_policy(args):
    import torch
    from .policy import Policy

    torch.set_num_threads(1)
    profile = policy_config(args.policy_config)
    return profile, Policy(profile, args.checkpoint)


def replay(args):
    parser = StreamParser()
    checked = 0
    policy = None
    recorded_digest = None
    if args.checkpoint or args.policy_config:
        if not args.checkpoint or not args.policy_config:
            raise ValueError("replay inference needs both --checkpoint and --policy-config")
        from .commands import limit_target, policy_target
        from .observations import History

        _, policy = load_policy(args)
        hardware = (hardware_config(read_yaml(args.hardware), profile_path=args.hardware)
                    if args.hardware else None)
        history = History()

    tactile_boards = set()
    motor_ids = set()

    def consume(data, stamp=None):
        from .protocol import MotorResponse

        for frame in parser.feed(data, stamp):
            if isinstance(frame, MotorResponse):
                motor_ids.add(frame.motor_id)
            else:
                tactile_boards.add(frame.board_id)

    if args.input_format == "raw" or args.input_format == "auto" and args.input.suffix != ".jsonl":
        with args.input.open("rb") as stream:
            for data in iter(lambda: stream.read(4096), b""):
                consume(data)
    else:
        with args.input.open(encoding="utf-8") as stream:
            for line in stream:
                if not line.strip():
                    continue
                event = json.loads(line)
                kind = event["kind"]
                if kind == "rx":
                    consume(bytes.fromhex(event["data"]), event["at"])
                elif kind == "profile":
                    recorded_digest = event.get("checkpoint_sha256")
                elif kind == "tick" and policy is not None:
                    if recorded_digest != policy.sha256:
                        raise ValueError("replay checkpoint does not match the recorded session")
                    if event["index"] == 0:
                        history.seed(event["measured"], event["committed"])
                    elif event["index"] == checked:
                        history.append(event["measured"], event["committed"])
                    else:
                        raise ValueError("replay is missing a policy tick")
                    action = policy.predict(*history.inputs())
                    if len(event["action"]) != 17 or any(not math.isclose(a, b, abs_tol=1e-5)
                                                         for a, b in zip(action, event["action"])):
                        raise ValueError(f"replay action differs at tick {event['index']}")
                    target = policy_target(action, event["committed"])
                    if hardware:
                        target = limit_target(target, event["committed"], hardware.axes)
                    expected = event["candidate"] if hardware else event["sim_target"]
                    if len(expected) != 17 or any(not math.isclose(a, b, abs_tol=1e-6)
                                                  for a, b in zip(target, expected)):
                        raise ValueError(f"replay target differs at tick {event['index']}")
                    checked += 1
    if policy is not None and not checked:
        raise ValueError("policy replay requires recorded control ticks")
    print(json.dumps({"motor_frames": parser.motor_frames, "motor_ids": sorted(motor_ids),
                      "tactile_frames": parser.tactile_frames, "tactile_boards": sorted(tactile_boards),
                      "motor_errors": parser.motor_errors, "tactile_errors": parser.tactile_errors,
                      "discarded_bytes": parser.discarded_bytes, "pending_bytes": len(parser.buffer),
                      "verified_ticks": checked}))


def monitor(link, seconds):
    end = monotonic() + seconds
    while True:
        motors, tactile = link.telemetry()
        print(json.dumps({"motors": [asdict(frame) for frame in motors], "tactile_counts": tactile}), flush=True)
        if link.error is not None:
            raise RuntimeError(f"serial monitor ended: {link.error}")
        remaining = end - monotonic()
        if remaining <= 0:
            return
        sleep(min(1., remaining))


def confirm_pregrasp():
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print("阶段 1：确认灵巧手到预抓姿的全程空间无障碍。输入 yes 后才使能和移动：", flush=True)
    return sys.stdin.readline().strip().lower() == "yes"


def begin_policy_confirmation():
    termios.tcflush(sys.stdin, termios.TCIFLUSH)
    print("阶段 2：已到达并保持预抓姿。确认策略运行空间无障碍，输入 yes 开始，Ctrl+C 停止：", flush=True)

    def poll():
        if select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.readline().strip().lower() == "yes"
        return None

    return poll


def operate(args):
    mode = args.mode
    data = read_yaml(args.hardware) if args.hardware else {}
    hardware = None
    if mode == "run":
        policy_profile, policy = load_policy(args)
        print(f"Stage 2 CPU inference verified, SHA-256 {policy.sha256}", flush=True)
        if not args.arm:
            if data:
                hardware_config(data, profile_path=args.hardware)
                print("Hardware profile validated")
            return
        hardware = hardware_config(data, profile_path=args.hardware)
        if policy_profile.get("checkpoint_sha256") != policy.sha256:
            raise ValueError("armed operation requires the verified checkpoint hash in the policy profile")
        if args.port and args.port != data.get("port"):
            raise ValueError("armed port must match the calibrated hardware profile")
        if args.seconds is not None and not 0 < args.seconds <= hardware.max_run_seconds:
            raise ValueError("requested duration exceeds configured runtime limit")
        if not sys.stdin.isatty():
            raise ValueError("--arm requires an interactive terminal for both safety confirmations")
    elif mode in ("probe-disabled", "calibrate-zero") and not args.execute:
        raise ValueError(f"{mode} sends commands and requires --execute")

    port = port_config(data, args.port)
    identify_port(data, port)
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        raise ValueError("--seconds must be positive and finite")
    write_timeout = hardware.write_timeout if hardware else .2
    csv_path = None
    if mode == "run":
        log_dir = Path("deploy/logs").resolve()
        log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        csv_path = log_dir / f"stage2_{stamp}.csv"
    record = Recorder(args.record)
    record_position = PositionRecorder(csv_path)
    try:
        with record, record_position:
            if csv_path:
                print(f"Recording policy positions to {csv_path}", flush=True)
            link = Transport(serial_factory(port, write_timeout), writable=(mode != "monitor"),
                             stop_on_close=(mode == "run"),
                             reply_lifetime=hardware.reply_lifetime if hardware else .25,
                             write_timeout=write_timeout, record=record)
            try:
                if mode == "run":
                    record(kind="profile", at=monotonic(), session=link.session,
                           checkpoint_sha256=policy.sha256, policy=policy_profile, hardware=data)
                with link:
                    if mode == "monitor":
                        monitor(link, args.seconds or 10.)
                    elif mode == "probe-disabled":
                        result = disabled_probe(link, slot=.003, timeout=.2)
                        print(json.dumps([asdict(response) for response in result.responses]))
                    elif mode == "calibrate-zero":
                        result = calibrate_zero(link, args.motor, slot=.003, timeout=.2)
                        print(json.dumps(asdict(result)))
                        print("Zero-valid status observed. Verify the physical zero before updating calibration.")
                    else:
                        count = run_policy(
                            link, hardware, policy, record, args.seconds,
                            confirm_prepare=confirm_pregrasp, begin_policy_confirmation=begin_policy_confirmation,
                            record_position=record_position,
                        )
                if mode == "run":
                    if not link.stop_written:
                        raise TransportError("one or more broadcast disable writes failed")
                    print(f"Completed {count} policy ticks")
            except (Exception, KeyboardInterrupt) as exc:
                record(kind="fault", at=monotonic(), session=link.session, error=str(exc))
                raise
            finally:
                if mode == "run":
                    print(f"Broadcast DISABLE: {link.stop_writes}/{STOP_BROADCASTS} writes completed. "
                          "Board execution requires independent confirmation.", file=sys.stderr)
    finally:
        for recording in (record, record_position):
            if recording.error or recording.dropped:
                print(f"Recording {recording.path} dropped {recording.dropped} entries. "
                      f"Writer error {recording.error}", file=sys.stderr)


def main(argv=None):
    root = argparse.ArgumentParser(description=__doc__)
    modes = root.add_subparsers(dest="mode", required=True)
    play = modes.add_parser("replay")
    play.add_argument("input", type=Path)
    play.add_argument("--input-format", default="auto", choices=("auto", "raw", "jsonl"))
    play.add_argument("--policy-config", type=Path)
    play.add_argument("--checkpoint", type=Path)
    play.add_argument("--hardware", type=Path)
    for name in ("monitor", "probe-disabled", "calibrate-zero", "run"):
        sub = modes.add_parser(name)
        sub.add_argument("--port")
        sub.add_argument("--hardware", type=Path)
        sub.add_argument("--record", type=Path)
        sub.add_argument("--seconds", type=float, help="monitor or policy duration")
        if name in ("probe-disabled", "calibrate-zero"):
            sub.add_argument("--execute", action="store_true")
        if name == "calibrate-zero":
            sub.add_argument("--motor", type=int, choices=range(17), required=True)
        if name == "run":
            sub.add_argument("--arm", action="store_true")
            sub.add_argument("--policy-config", type=Path, required=True)
            sub.add_argument("--checkpoint", type=Path, required=True)
    args = root.parse_args(argv)

    stopping = False

    def interrupted(_sig, _frame):
        nonlocal stopping
        if not stopping:
            stopping = True
            raise KeyboardInterrupt

    previous = {sig: signal.signal(sig, interrupted) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        (replay if args.mode == "replay" else operate)(args)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"{args.mode}: {exc}", file=sys.stderr)
        return 1
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return 0
