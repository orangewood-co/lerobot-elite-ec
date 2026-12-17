"""LeRobot's direct end-effector interface backed by timed EC speed commands."""

import ctypes
import logging
import math
import sys
import time
from dataclasses import dataclass
from ipaddress import IPv4Address
from pathlib import Path

import numpy as np
from lerobot.robots import Robot, RobotConfig
from scipy.spatial.transform import Rotation

from .controller import ECClient, ECError, vector6

logger = logging.getLogger(__name__)
EE = ("ee.x", "ee.y", "ee.z", "ee.wx", "ee.wy", "ee.wz")
JOINTS = tuple(f"joint{i}.pos" for i in range(1, 7))

# One short command per fresh observation, with no background retransmission.
DURATION_S = 0.1
ACCELERATION = {"acc": 200, "arot": 30}  # mm/s², deg/s²
GAIN = 10.0  # s^-1. The adapter's default 2 mm offset requests 20 mm/s.


@RobotConfig.register_subclass("elite_ec")
@dataclass(kw_only=True)
class EliteECConfig(RobotConfig):
    ip: str | None = None
    port: int = 8055
    enable_motion: bool = False
    max_linear_mm_s: float = 20.0
    max_angular_deg_s: float = 3.0
    max_travel_mm: float = 50.0
    max_rotation_deg: float = 10.0

    def __post_init__(self):
        super().__post_init__()
        if type(self.enable_motion) is not bool or (self.enable_motion and not self.ip):
            raise ValueError("Motion requires enable_motion=True and an explicit controller IP")
        if self.ip is not None:
            IPv4Address(self.ip)
        if not 1 <= self.port <= 65535:
            raise ValueError("Invalid EC port")
        for key, limit in (
            ("max_linear_mm_s", 20),
            ("max_angular_deg_s", 3),
            ("max_travel_mm", math.inf),
            ("max_rotation_deg", 180),
        ):
            value = getattr(self, key)
            if not math.isfinite(value) or not 0 < value <= limit:
                raise ValueError(f"{key} must be positive, finite and at most {limit}")


def _load_hidapi() -> ctypes.CDLL | None:
    # easyhid on Apple Silicon may not find Homebrew's libhidapi by name.
    if sys.platform == "darwin":
        for prefix in ("/opt/homebrew", "/usr/local"):
            library = Path(prefix) / "opt/hidapi/lib/libhidapi.dylib"
            if library.exists():
                return ctypes.CDLL(str(library), mode=ctypes.RTLD_GLOBAL)
    return None


def _limit(vector: np.ndarray, maximum: float) -> np.ndarray:
    norm = np.linalg.norm(vector)
    if norm < 1e-6:
        return np.zeros(3)
    return vector * min(1.0, maximum / norm)


def _delta(target: np.ndarray, current: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Base-frame displacement in mm and shortest rotation in degrees."""
    rotation = Rotation.from_rotvec(target[3:]) * Rotation.from_rotvec(current[3:]).inv()
    return (target[:3] - current[:3]) * 1000, rotation.as_rotvec(degrees=True)


def _pose_dict(pose: np.ndarray) -> dict[str, float]:
    return dict(zip(EE, pose.tolist(), strict=True))


class EliteEC(Robot):
    config_class = EliteECConfig
    name = "elite_ec"
    supports_command_hold = True

    def __init__(self, config: EliteECConfig):
        super().__init__(config)
        self.config = config
        # Stock LeRobot creates the robot before it connects to the SpaceMouse.
        self._hidapi = _load_hidapi()
        self._client: ECClient | None = None
        self._connected = False
        self._moving = False
        self._released = False
        self.armed = False
        self.velocity = np.zeros(6)
        self._observed_at: float | None = None
        self._last_command = 0.0
        self._convention = "rotvec"
        self._pose = np.zeros(6)
        self._origin = np.zeros(6)

    @property
    def observation_features(self):
        return dict.fromkeys((*JOINTS, *EE), float)

    @property
    def action_features(self):
        # Keep enabled through the SpaceMouse plugin's FilterActionKeys step.
        return {"enabled": bool, **dict.fromkeys(EE, float)}

    @property
    def is_connected(self):
        return self._connected

    @property
    def is_calibrated(self):
        return True  # Calibration and the active TCP are owned by the EC.

    def calibrate(self):
        pass

    def connect(self, calibrate: bool = True):
        if self.is_connected:
            raise ECError("Already connected")
        try:
            if self.config.ip:
                self._client = ECClient(
                    self.config.ip, self.config.port, motion=self.config.enable_motion
                )
                self._client.connect()
                self._convention = self._client.detect_orientation()
                self.configure()
                _, self._origin = self._client.observe(self._convention)
            self._connected = True
        except BaseException:
            self.disconnect()
            raise

    def configure(self):
        if self._client and self.config.enable_motion:
            self._client.require_ready()
            self._tool = self._client.remote_tool()
            logger.warning("LIVE EC motion enabled with tool %s. Release button to stop.", self._tool)
        else:
            logger.info("EC preview only. Motion commands are disabled.")

    def get_observation(self):
        if not self.is_connected:
            raise ConnectionError("Elite EC is disconnected")
        try:
            self._observed_at = time.monotonic()
            if self._client:
                joints, self._pose = self._client.observe(self._convention)
            else:
                # Offline input preview uses a fixed reference, not simulated feedback.
                joints = np.zeros(6)
            return dict(zip(JOINTS, joints.tolist(), strict=True)) | _pose_dict(self._pose)
        except BaseException:
            self._abort()
            raise

    def _requested_velocity(self, action: dict) -> np.ndarray:
        enabled = action.get("enabled")
        if not isinstance(enabled, (bool, np.bool_)):
            raise ValueError("Expected the SpaceMouse adapter's boolean enabled flag")
        if not enabled:
            self.armed = False
            self._released = True
            return np.zeros(6)

        target = vector6([action[key] for key in EE], "EE target")
        linear, angular = _delta(target, self._pose)
        if np.linalg.norm(linear) > 10 or np.linalg.norm(angular) > 2:
            raise ECError("Target too far from measured TCP. Check adapter steps and units.")
        velocity = np.concatenate(
            (
                _limit(linear * GAIN, self.config.max_linear_mm_s),
                _limit(angular * GAIN, self.config.max_angular_deg_s),
            )
        )
        # Require a release and a centered press before accepting any deflection.
        if self._released:
            self.armed = not velocity.any()
            self._released = False
        return velocity if self.armed else np.zeros(6)

    def _check_travel(self, velocity: np.ndarray):
        linear, angular = _delta(self._pose, self._origin)
        for offset, speed, limit, accel, label in (
            (linear, velocity[:3], self.config.max_travel_mm, ACCELERATION["acc"], "translation"),
            (angular, velocity[3:], self.config.max_rotation_deg, ACCELERATION["arot"], "rotation"),
        ):
            # Reserve one command and a nominal deceleration distance. This is a
            # software travel guard, not the controller's protective workspace.
            magnitude = np.linalg.norm(speed)
            margin = magnitude * DURATION_S + magnitude**2 / (2 * accel)
            if np.linalg.norm(offset) + margin >= limit:
                raise ECError(f"Reached {label} guard relative to the connection pose")

    def _drive(self, velocity: np.ndarray, observed_at: float):
        client = self._client
        if client is None or not self.config.enable_motion:
            return
        self._check_travel(velocity)
        client.require_ready(moving=self._moving)
        if client.remote_tool() != self._tool:
            raise ECError("Remote tool changed during teleoperation")
        now = time.monotonic()
        if now - observed_at >= DURATION_S or (self._moving and now - self._last_command >= DURATION_S):
            raise ECError("Stale controller feedback or missed command deadline")
        # A lost reply does not mean the controller failed to start moving.
        self._moving = True
        self._last_command = now
        result = client.call("moveBySpeedl", {"v": velocity.tolist(), **ACCELERATION, "t": DURATION_S})
        if result is not True:
            raise ECError(f"moveBySpeedl rejected: {result!r}")

    def send_action(self, action):
        if not self.is_connected:
            raise ConnectionError("Elite EC is disconnected")
        try:
            observed_at, self._observed_at = self._observed_at, None
            if observed_at is None:
                raise ECError("Call get_observation() before each action")
            self.velocity = self._requested_velocity(action)
            if self.velocity.any():
                self._drive(self.velocity, observed_at)
            else:
                self._stop()
            # Return the bounded target in the same SI representation as the adapter.
            pose = self._pose.copy()
            pose[:3] += self.velocity[:3] / (1000 * GAIN)
            step = Rotation.from_rotvec(self.velocity[3:] / GAIN, degrees=True)
            pose[3:] = (step * Rotation.from_rotvec(pose[3:])).as_rotvec()
            return {"enabled": self.armed, **_pose_dict(pose)}
        except BaseException:
            self._abort()
            raise

    def _stop(self):
        self.velocity = np.zeros(6)
        if self._moving:
            self._moving = False
            try:
                if self._client.call("stopl", ACCELERATION) is not True:
                    raise ECError("EC did not acknowledge stopl. Check the pendant immediately.")
            except BaseException:
                self._connected = False
                self._client.disconnect()
                raise

    def hold(self):
        self.armed = self._released = False
        self._observed_at = None
        self._stop()

    def _abort(self):
        try:
            self.disconnect()
        except Exception:
            logger.exception("Failed to confirm EC stop. Check the pendant immediately.")

    def disconnect(self):
        try:
            self.hold()
        finally:
            self._connected = False
            if self._client is not None:
                self._client.disconnect()
                self._client = None
