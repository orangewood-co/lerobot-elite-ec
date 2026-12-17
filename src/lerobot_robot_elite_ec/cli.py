"""Commission an Elite EC without exposing raw motion or setup RPCs."""

import argparse
import time

from lerobot_teleoperator_spacemouse import (
    SpaceMouseTeleop,
    SpaceMouseTeleopConfig,
    make_spacemouse_robot_action_processor,
)
from lerobot_teleoperator_spacemouse.spacemouse import zero_action

from .controller import ECClient, ECError
from .robot import DURATION_S, EliteEC, EliteECConfig


def check(config: EliteECConfig):
    client = ECClient(config.ip, config.port)
    try:
        client.connect()
        print(f"Read-only EC connection to {config.ip}:{config.port}")
        print("Software version", client.call("getSoftVersion"))
        print("Mode", client.getRobotMode(), "  State", client.getStatus())
        convention = client.detect_orientation()
        print("EC orientation convention", convention)
        start = time.monotonic()
        joints, pose = client.observe(convention)
        print("Joints (deg)", joints.round(3))
        print("Base TCP (mm)", (pose[:3] * 1000).round(3))
        print("Rotation vector (rad)", pose[3:].round(5))
        client.require_ready()
        tool = client.remote_tool()
        elapsed = time.monotonic() - start
        print("Remote tool", tool)
        print(f"One feedback and readiness cycle took {elapsed * 1000:.1f} ms.")
        if elapsed >= DURATION_S:
            raise ECError("Feedback exceeded the live command deadline. Check the LAN and controller.")
        print("Controller state checks passed. No motion commands sent.")
    finally:
        client.disconnect()


def _status(robot: EliteEC) -> str:
    state = "ENABLED" if robot.armed else "LOCKED "
    values = " ".join(f"{x:+6.2f}" for x in robot.velocity)
    return f"{state}  {values}"


def demo():
    """Exercise the real SpaceMouse processor with synthetic input and no devices."""
    with EliteEC(EliteECConfig()) as robot:
        process = make_spacemouse_robot_action_processor(SpaceMouseTeleopConfig().adapter, robot)
        print("OFFLINE demo     X      Y      Z     WX     WY     WZ    (mm/s, deg/s)")
        for label, enabled, motion in (
            ("release", False, {}),
            ("press", True, {}),
            ("push", True, {"target_x": 0.5}),
            ("twist", True, {"target_wz": -1.0}),
            ("release", False, {"target_x": 1.0}),
        ):
            obs = robot.get_observation()
            robot.send_action(process((zero_action(enabled=enabled) | motion, obs)))
            print(f"{label:8} {_status(robot)}")


def teleop(config: EliteECConfig, device: str | None, button: int):
    robot = EliteEC(config)
    mouse_config = SpaceMouseTeleopConfig(
        device=device,
        require_enable_button=True,
        enable_button=button,
        use_gripper=False,
        deadzone=0.12,
        input_timeout_s=0.08,
    )
    mode = "LIVE" if config.enable_motion else "READ-ONLY" if config.ip else "OFFLINE"
    print(f"{mode}   Release button {button}, center the puck, then hold the button to enable.")
    print("Release to stop. Ctrl-C exits. Values are requested mm/s and deg/s.")
    print("              X      Y      Z     WX     WY     WZ")
    with SpaceMouseTeleop(mouse_config) as mouse, robot:
        process = make_spacemouse_robot_action_processor(mouse_config.adapter, robot)
        while True:
            start = time.monotonic()
            obs = robot.get_observation()
            action = mouse.get_action()
            if not mouse.is_connected:
                raise ConnectionError("SpaceMouse disconnected")
            robot.send_action(process((action, obs)))
            print("\r" + _status(robot), end="", flush=True)
            time.sleep(max(0.0, 1 / 30 - (time.monotonic() - start)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("demo", help="scripted preview, no hardware or network")
    probe = commands.add_parser("check", help="read controller feedback and readiness, no motion")
    run = commands.add_parser(
        "teleop", allow_abbrev=False, help="preview SpaceMouse input or opt in to live control"
    )
    for sub in (probe, run):
        sub.add_argument("--ip", required=sub is probe, help="EC controller IPv4 address")
        sub.add_argument("--port", default=8055, type=int)
    run.add_argument("--device", help="pyspacemouse device name or path (default: auto)")
    run.add_argument("--button", type=int, default=0, help="hold-to-enable button index (default: 0)")
    run.add_argument("--live", action="store_true", help="allow physical motion, requires --ip")
    args = parser.parse_args()
    try:
        if args.command == "demo":
            demo()
        elif args.command == "check":
            check(EliteECConfig(ip=args.ip, port=args.port))
        else:
            if args.button < 0:
                parser.error("--button must be non-negative")
            if args.live and not args.ip:
                parser.error("--live requires --ip")
            config = EliteECConfig(ip=args.ip, port=args.port, enable_motion=args.live)
            teleop(config, args.device, args.button)
    except KeyboardInterrupt:
        print("\nExited.")
    except (OSError, RuntimeError, ValueError) as exc:
        raise SystemExit(f"\n{exc}") from None
