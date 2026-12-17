"""Elite EC control socket. See EC SDK-Socket manual 3.8.2, chapters 1 and 2."""

import json
import socket
import time
from typing import Any

import numpy as np
from robot.SDK import Robot as SDKRobot
from scipy.spatial.transform import Rotation

# Read-only controller calls used by this plugin, including a pure pose calculation.
READ_METHODS = {
    "getSoftVersion",
    "getRobotMode",
    "getRobotState",
    "getServoStatus",
    "getMotorStatus",
    "get_estop_status",
    "getCollisionState",
    "get_collision_enable_status",
    "getAutoRunToolNumber",
    "get_tcp_pose",
    "get_joint_pos",
    "poseMul",
}
MOTION_METHODS = {"moveBySpeedl", "stopl"}


class ECError(RuntimeError):
    """Controller rejected the command, or its response cannot be trusted."""


class ECClient(SDKRobot):
    """Keep EliteEC-SDK's execute() interface, with bounded, framed socket I/O."""

    def __init__(self, ip: str, port: int, *, motion: bool = False):
        super().__init__(ip, port)
        self._motion = motion
        self._sequence = 0

    def connect(self):
        if self.connect_success:
            raise ECError("Already connected")
        self.sock = socket.create_connection((self.ip_address, self.port), timeout=2.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connect_success = True
        return [True, f"Connected to {self.ip_address}:{self.port}"]

    def disconnect(self):
        self.connect_success = False
        return super().disconnect()

    def _readline(self, deadline: float) -> bytes:
        # Exactly one request in flight. Reject trailing data or lost framing.
        data = bytearray()
        while len(data) < 65536:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("EC reply timed out")
            self.sock.settimeout(remaining)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("EC closed the socket before completing a reply")
            data.extend(chunk)
            if b"\n" in chunk:
                line, _, extra = data.partition(b"\n")
                if extra.strip():
                    raise ECError("Unexpected data following EC reply")
                return bytes(line)
        raise ECError("EC reply exceeds 64 KiB")

    def sendCMD(self, cmd, params=None, id=None):  # noqa: N802  (EliteEC-SDK hook)
        if cmd not in READ_METHODS and not (self._motion and cmd in MOTION_METHODS):
            raise ECError(f"Command disallowed in this session: {cmd}")
        if not self.connect_success:
            raise ConnectionError("EC socket is disconnected")
        self._sequence += 1
        request_id = self._sequence if id is None else id
        request = {"jsonrpc": "2.0", "method": cmd, "params": params or [], "id": request_id}
        packet = json.dumps(request, allow_nan=False).encode() + b"\n"
        timeout = 0.15 if self._motion else 1.0
        deadline = time.monotonic() + timeout
        self.sock.settimeout(timeout)
        self.sock.sendall(packet)
        reply = json.loads(self._readline(deadline))
        if (
            not isinstance(reply, dict)
            or reply.get("jsonrpc") != "2.0"
            or type(reply.get("id")) is not int
            or reply["id"] != request_id
        ):
            raise ECError(f"Invalid or mismatched reply for {cmd}")
        if "error" in reply or "result" not in reply:
            raise ECError(f"{cmd} failed: {reply.get('error', 'missing result')}")
        value = reply["result"]
        # EC usually returns a JSON-encoded string inside the JSON-RPC envelope.
        if isinstance(value, str):
            try:
                value = json.loads(value)
            except json.JSONDecodeError:
                if cmd != "getSoftVersion":
                    raise ECError(f"Invalid result for {cmd}") from None
        return True, value, request_id

    def call(self, method: str, params: dict | None = None) -> Any:
        if not self.connect_success:
            raise ConnectionError("EC socket is disconnected")
        try:
            _, result = self.execute(method, params)
        except (OSError, ValueError) as exc:
            raise ECError(f"{method} failed: {exc}") from exc
        return result

    def remote_tool(self) -> int:
        tool = self.call("getAutoRunToolNumber")
        if type(tool) is not int or not 0 <= tool <= 7:
            raise ECError(f"Invalid remote tool number: {tool!r}")
        return tool

    def require_ready(self, *, moving: bool = False) -> None:
        checks = {
            "getRobotMode": 2,  # Remote
            "get_estop_status": 0,
            "getCollisionState": 0,
            "get_collision_enable_status": 1,
            "getMotorStatus": 1,  # synchronized
            "getServoStatus": 1,
        }
        for method, expected in checks.items():
            result = self.call(method)
            if type(result) not in (int, bool) or result != expected:
                raise ECError(f"{method} returned {result!r}, expected {expected}. Check the pendant.")
        state = self.call("getRobotState")
        # Only accept RUNNING while renewing this session's own command.
        if type(state) is not int or state not in ((0, 3) if moving else (0,)):
            raise ECError(f"Cannot command EC in state {state!r}. Check the pendant.")

    def detect_orientation(self) -> str:
        """Identify the Rx/Ry/Rz convention with a synthetic transform, without moving."""
        angles = [0.35, -0.48, 0.72]
        offset = [80, 30, -50]
        result = vector6(
            self.call(
                "poseMul",
                {
                    "pose1": [0, 0, 0, *angles],
                    "pose2": [*offset, 0, 0, 0],
                    "unit_type": 1,
                },
            ),
            "poseMul",
        )
        for convention in ("xyz", "XYZ", "rotvec"):
            predicted = orientation(angles, convention).apply(offset)
            if np.allclose(predicted, result[:3], atol=0.01, rtol=0):
                return convention
        raise ECError(f"Unrecognized EC pose convention (poseMul returned {result.tolist()})")

    def observe(self, convention: str) -> tuple[np.ndarray, np.ndarray]:
        joints = vector6(self.call("get_joint_pos"), "get_joint_pos")
        pose = vector6(
            self.call(
                "get_tcp_pose",
                {
                    "coordinate_num": -1,
                    "tool_num": -1,
                    "unit_type": 1,
                },
            ),
            "get_tcp_pose",
        )
        pose[:3] /= 1000  # mm to m
        pose[3:] = orientation(pose[3:], convention).as_rotvec()
        return joints, pose


def orientation(angles, convention: str) -> Rotation:
    if convention == "rotvec":
        return Rotation.from_rotvec(angles)
    return Rotation.from_euler(convention, angles)


def vector6(values, source: str) -> np.ndarray:
    data = np.asarray(values)
    if (
        data.shape != (6,)
        or data.dtype.kind not in "iuf"
        or any(isinstance(x, (bool, np.bool_)) for x in values)
        or not np.isfinite(data).all()
    ):
        raise ECError(f"{source} must supply six finite numbers")
    return data.astype(float)
