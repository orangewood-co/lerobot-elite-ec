import math
import sys
import time
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
from lerobot.robots import RobotConfig, make_robot_from_config
from lerobot_teleoperator_spacemouse import (
    SpaceMouseAdapterConfig,
    SpaceMouseTeleop,
    SpaceMouseTeleopConfig,
    make_spacemouse_robot_action_processor,
)
from lerobot_teleoperator_spacemouse.spacemouse import state_to_action, zero_action

from lerobot_robot_elite_ec import EliteEC, EliteECConfig
from lerobot_robot_elite_ec.cli import check, demo
from lerobot_robot_elite_ec.controller import ECClient, ECError


@pytest.fixture
def robot(ec):
    with EliteEC(ec.config) as arm:
        yield arm


@pytest.fixture
def frame(robot):
    process = make_spacemouse_robot_action_processor(SpaceMouseAdapterConfig(), robot)

    def send(enabled=True, **axes):
        obs = robot.get_observation()
        return robot.send_action(process((zero_action(enabled=enabled) | axes, obs)))

    return send


@pytest.fixture
def armed(frame):
    frame(False)
    frame()
    return frame


def test_plugin_and_offline_demo(capsys):
    config = RobotConfig.get_choice_class("elite_ec")()
    assert isinstance(make_robot_from_config(config), EliteEC)
    demo()
    out = capsys.readouterr().out
    assert "+10.00" in out and "-2.86" in out and out.count("LOCKED") == 2


def test_read_only(ec, capsys):
    config = replace(ec.config, enable_motion=False)
    check(config)
    assert "3.8.2" in capsys.readouterr().out
    with EliteEC(config) as arm:
        process = make_spacemouse_robot_action_processor(SpaceMouseAdapterConfig(), arm)
        for enabled, x in [(False, 0), (True, 0), (True, 1)]:
            obs = arm.get_observation()
            assert obs.keys() == arm.observation_features.keys()
            assert obs["ee.x"] == 0.3 and obs["joint2.pos"] == -90
            arm.send_action(process((zero_action(enabled=enabled) | {"target_x": x}, obs)))
        assert arm.velocity[0] == pytest.approx(20)
    assert not ec.motion()
    assert all(r["method"].startswith("get") or r["method"] == "poseMul" for r in ec.requests)
    pose = next(r for r in ec.requests if r["method"] == "get_tcp_pose")
    assert pose["params"] == {"coordinate_num": -1, "tool_num": -1, "unit_type": 1}


def test_requires_release_then_centered_press(ec, frame, robot):
    frame()
    frame(target_x=1)
    frame(False)
    frame(target_y=0.2)
    frame()
    frame(target_y=1)
    assert not robot.armed and not ec.motion()
    frame(False)
    frame()
    assert robot.armed
    frame(target_x=1)
    ec.results["getRobotState"] = 3
    frame(target_y=0.5)
    frame(False, target_x=1)
    frame(False)
    move, next_move, stop = ec.motion()
    assert move["params"]["v"] == pytest.approx([20, 0, 0, 0, 0, 0])
    assert next_move["params"]["v"] == pytest.approx([0, 10, 0, 0, 0, 0])
    assert move["params"]["t"] == 0.1
    assert stop["method"] == "stopl" and stop["params"] == {"acc": 200, "arot": 30}
    assert not robot.armed


def test_diagonal_caps_and_hold(ec, armed, robot):
    sent = armed(target_x=1, target_y=1, target_z=1, target_wx=1, target_wy=-1, target_wz=1)
    assert sent.keys() == robot.action_features.keys()
    velocity = ec.motion()[0]["params"]["v"]
    assert np.linalg.norm(velocity[:3]) == pytest.approx(20)
    assert np.linalg.norm(velocity[3:]) == pytest.approx(3)
    assert sent["ee.x"] == pytest.approx(0.3 + 0.002 / math.sqrt(3))
    robot.hold()
    assert not robot.armed and ec.motion()[-1]["method"] == "stopl"


@pytest.mark.parametrize("angle", [math.pi / 2, math.pi - 0.001])
def test_tool_rotation_is_mapped_to_base_and_wraps(ec, angle):
    # Start a new session with the TCP rotated, so the travel guard is relative to that pose.
    ec.results["get_tcp_pose"][5] = angle
    with EliteEC(ec.config) as arm:
        process = make_spacemouse_robot_action_processor(SpaceMouseAdapterConfig(), arm)
        for enabled, wx, wz in [(False, 0, 0), (True, 0, 0), (True, 0.5, 0.5)]:
            obs = arm.get_observation()
            action = zero_action(enabled=enabled) | {"target_wx": wx, "target_wz": wz}
            arm.send_action(process((action, obs)))
        w = math.degrees(0.025)
        assert arm.velocity[3:] == pytest.approx([w * math.cos(angle), w * math.sin(angle), w], abs=1e-7)
    assert ec.motion()[-1]["method"] == "stopl"


def test_stale_spacemouse_report_stops_even_with_button_held(robot, armed, ec):
    armed(target_x=0.5)
    cfg = SpaceMouseTeleopConfig(require_enable_button=True, enable_button=0, use_gripper=False)
    state = SimpleNamespace(y=1, t=10, buttons=[1, 0])
    stale = state_to_action(state, cfg, now=10.2)
    assert stale["enabled"] and stale["target_x"] == 0
    process = make_spacemouse_robot_action_processor(cfg.adapter, robot)
    robot.send_action(process((stale, robot.get_observation())))
    assert ec.motion()[-1]["method"] == "stopl"


@pytest.mark.parametrize(
    "key,value",
    [
        ("getRobotMode", 1),
        ("getRobotState", 3),
        ("getRobotState", 4),
        ("getServoStatus", False),
        ("getMotorStatus", 0),
        ("get_estop_status", 1),
        ("getCollisionState", 1),
        ("get_collision_enable_status", 0),
        ("getAutoRunToolNumber", None),
        ("poseMul", [0] * 6),
    ],
)
def test_refuse_unready_controller(ec, key, value):
    ec.results[key] = value
    arm = EliteEC(ec.config)
    with pytest.raises(ECError):
        arm.connect()
    assert not arm.is_connected and not ec.motion()


@pytest.mark.parametrize(
    "key,value",
    [
        ("getRobotState", 5),
        ("getAutoRunToolNumber", 3),
        ("getMotorStatus", False),
        ("get_tcp_pose", [float("nan")] * 6),
        ("get_joint_pos", [10]),
        ("getServoStatus", {"id": -1, "result": "true"}),
        ("getRobotMode", {"error": {"code": -32693, "message": "bad state"}}),
        ("get_tcp_pose", [349, -125, 500, 0, 0, 0]),
        ("get_tcp_pose", [300, -125, 500, 0, 0, 0.18]),
    ],
)
def test_abort_after_feedback_fault(ec, armed, robot, key, value):
    armed(target_x=1)
    ec.results[key] = value
    with pytest.raises(ECError):
        armed(target_x=1)
    assert [r["method"] for r in ec.motion()] == ["moveBySpeedl", "stopl"]
    assert not robot.is_connected


@pytest.mark.parametrize("fault", ["stale", "reused", "missing_enable", "nonfinite", "wrong_units"])
def test_bad_action_stops(ec, armed, robot, fault):
    armed(target_x=0.5)
    obs = robot.get_observation()
    action = {"enabled": True, **obs, "ee.x": 0.301}
    if fault == "stale":
        robot._observed_at = time.monotonic() - 1
    elif fault == "reused":
        robot._observed_at = None
    elif fault == "missing_enable":
        del action["enabled"]
    elif fault == "nonfinite":
        action["ee.x"] = np.inf
    else:
        action["ee.x"] = 301
    with pytest.raises((ECError, ValueError)):
        robot.send_action(action)
    assert [r["method"] for r in ec.motion()] == ["moveBySpeedl", "stopl"]
    assert not robot.is_connected


def test_rejected_command_attempts_stop(ec, armed):
    ec.results["moveBySpeedl"] = False
    with pytest.raises(ECError, match="rejected"):
        armed(target_x=0.5)
    assert ec.motion()[-1]["method"] == "stopl"


def test_readonly_socket_allowlist_and_multipart_reply(ec):
    ec.results["getSoftVersion"] = "v" * 5000
    client = ECClient(ec.config.ip, ec.config.port)
    try:
        client.connect()
        assert client.call("getSoftVersion") == "v" * 5000
        for method in ("set_servo_status", "clearAlarm", "moveBySpeedl", "stopl"):
            with pytest.raises(ECError, match="disallowed"):
                client.call(method)
    finally:
        client.disconnect()
    assert len(ec.requests) == 1


@pytest.mark.parametrize(
    "kwargs",
    [
        {"enable_motion": True},
        {"enable_motion": "false"},
        {"max_linear_mm_s": 21},
        {"max_angular_deg_s": -1},
        {"max_travel_mm": float("nan")},
        {"port": 0},
    ],
)
def test_invalid_config(kwargs):
    with pytest.raises(ValueError):
        EliteECConfig(**kwargs)


def test_stock_lerobot_cli_with_real_plugin_and_fake_hid(monkeypatch, ec):
    from lerobot.scripts import lerobot_teleoperate
    from lerobot_teleoperator_spacemouse import patch_lerobot_teleoperate

    # Import order in this test differs from the console script's lazy discovery.
    patch_lerobot_teleoperate()
    values = iter([(0, 0), (1, 0), (1, 0.58), (0, 0)])

    class Device:
        def read(self):
            try:
                button, y = next(values)
            except StopIteration:
                raise KeyboardInterrupt from None
            return SimpleNamespace(t=time.perf_counter(), y=y, buttons=[button, 0])

        def close(self):
            pass

    monkeypatch.setattr(SpaceMouseTeleop, "connect", lambda self: setattr(self, "_device", Device()))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "lerobot-teleoperate",
            "--robot.type=elite_ec",
            "--robot.ip=127.0.0.1",
            f"--robot.port={ec.config.port}",
            "--robot.enable_motion=true",
            "--teleop.type=spacemouse",
            "--teleop.use_gripper=false",
            "--teleop.require_enable_button=true",
            "--teleop.enable_button=0",
            "--teleop.adapter.mode=eef",
            "--teleop.read_drain_count=1",
            "--teleop.deadzone=0.16",
            "--fps=30",
            "--teleop_time_s=2",
        ],
    )
    lerobot_teleoperate.main()
    assert [request["method"] for request in ec.motion()] == ["moveBySpeedl", "stopl"]
    assert ec.motion()[0]["params"]["v"] == pytest.approx([10, 0, 0, 0, 0, 0])


def test_timeout_sends_stop_and_does_not_retry(robot, armed, ec, monkeypatch):
    armed(target_x=0.2)
    client = robot._client
    readline = client._readline

    def drop_reply(deadline):
        response = readline(deadline)
        if ec.requests[-1]["method"] == "moveBySpeedl":
            raise TimeoutError("simulated lost acknowledgement")
        return response

    monkeypatch.setattr(client, "_readline", drop_reply)
    with pytest.raises(ECError, match="lost acknowledgement"):
        armed(target_x=0.5)
    assert [r["method"] for r in ec.motion()] == ["moveBySpeedl", "moveBySpeedl", "stopl"]
    assert not robot.is_connected


def test_stop_rejection_ends_the_session(ec, robot, armed):
    armed(target_x=1)
    ec.results["stopl"] = False
    with pytest.raises(ECError, match="stopl"):
        robot.hold()
    assert not robot.is_connected


def test_timed_out_previous_command_is_not_resumed(ec, robot, armed):
    armed(target_y=1)
    robot._last_command -= 1
    with pytest.raises(ECError, match="deadline"):
        armed(target_y=1)
    assert [r["method"] for r in ec.motion()] == ["moveBySpeedl", "stopl"]


@pytest.mark.parametrize("flags", [["--live"], ["--ip", "127.0.0.1", "--li"]])
def test_live_requires_explicit_opt_in(monkeypatch, flags):
    from lerobot_robot_elite_ec import cli

    monkeypatch.setattr(sys, "argv", ["elite-ec", "teleop", *flags])
    monkeypatch.setattr(cli, "teleop", lambda *args: pytest.fail("should not start"))
    with pytest.raises(SystemExit) as exc:
        cli.main()
    assert exc.value.code == 2


@pytest.mark.parametrize("live", [False, True])
def test_launcher_preview_and_interrupt_during_motion(monkeypatch, ec, capsys, live):
    from lerobot_robot_elite_ec import cli

    frames = iter([(0, 0), (1, 0), (1, 0.56)])

    def get_action(self):
        assert self.config.require_enable_button and not self.config.use_gripper
        try:
            pressed, y = next(frames)
        except StopIteration:
            raise KeyboardInterrupt from None
        return state_to_action(SimpleNamespace(buttons=[pressed, 0], y=y), self.config)

    device = SimpleNamespace(close=lambda: None)
    monkeypatch.setattr(SpaceMouseTeleop, "connect", lambda self: setattr(self, "_device", device))
    monkeypatch.setattr(SpaceMouseTeleop, "get_action", get_action)
    args = ["elite-ec", "teleop", "--ip", ec.config.ip, "--port", str(ec.config.port)]
    monkeypatch.setattr(sys, "argv", args + (["--live"] if live else []))
    cli.main()
    preview = capsys.readouterr().out
    assert "+10.00" in preview
    if live:
        assert "LIVE" in preview
        assert [r["method"] for r in ec.motion()] == ["moveBySpeedl", "stopl"]
    else:
        assert "READ-ONLY" in preview
        assert not ec.motion()
