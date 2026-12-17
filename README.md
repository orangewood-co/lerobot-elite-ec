# Elite EC × LeRobot SpaceMouse

Drive a six-axis Elite EC arm over Ethernet using its controller IP and a 3Dconnexion SpaceMouse. This is a [LeRobot robot plugin](https://huggingface.co/docs/lerobot/main/en/integrate_hardware) named `elite_ec`. It uses [EliteEC-SDK](https://github.com/tushgaurav/EliteEC-SDK) and the [SpaceMouse teleoperator](https://github.com/Jas000n/lerobot-teleoperator-spacemouse) in direct end-effector mode. It requires no arm URDF, serial port or SO-101 calibration. Gripper and digital outputs are untouched.

**Motion is off by default.** This driver has been tested with a loopback controller and simulated input. Physical direction, timing and stopping behavior still need verification on your EC.

**Testing on a different PC?** Start with the [Ubuntu setup and test guide](docs/ubuntu.md). It covers transferring the Git repository, installing the CPU-only environment, SpaceMouse access and checking the wired connection without moving the arm.

## Run the preview

After [installing the project](#fresh-installation-and-tests), run the scripted demo from the project directory.

```sh
source .venv/bin/activate
elite-ec demo
```

The demo exercises the installed SpaceMouse processor without a device or network connection. Expect a +10 mm/s X request, a −2.86°/s Z twist, then zeros.

Connect the SpaceMouse and run the offline input preview.

```sh
elite-ec teleop
```

1. Release both buttons and let the puck return to center. The display should say `LOCKED`.
2. Hold button **0** with the puck centered until the display says `ENABLED`. A press during a deflection stays locked until you release and try again.
3. Move one axis at a time. The display shows requested X, Y, Z in mm/s and WX, WY, WZ in degrees/s. The offline reference is fixed at zero. It does not model arm motion.
4. Release the button and verify all six values return to zero. Use Ctrl-C to exit.

Use `--button 1` to select the second button. Use `--device SpaceMouseWirelessNew` if auto-detection selects the wrong device. On macOS, close 3DconnexionHelper if it holds the device exclusively. The plugin loads Homebrew's HID library when available.

## Check the controller over LAN

Set `EC_IP` to the controller's actual IPv4 address. The example address is a placeholder. Make sure the computer can reach the controller over the wired LAN.

```sh
export EC_IP=192.168.1.200
elite-ec check --ip "$EC_IP"
elite-ec teleop --ip "$EC_IP"
```

Both commands are read-only. The first needs no mouse. It reports the software version, mode, state, joints, tool center point (TCP), orientation convention, remote tool and time for a feedback and readiness cycle. A failed readiness check exits with an error. Compare the feedback with the pendant. The second command previews mouse requests using the real TCP orientation.

The default control port is TCP 8055. Both commands accept `--port`. The protocol target is the supplied **EC SDK-Socket Manual v3.8.2**, especially §§2.2.1–2.2.2, 2.2.3.18–19 and 2.2.4.5. The manual lists `moveBySpeedl` for Remote mode on v2.16.2 and later. Older controllers may lack other required calls. A successful read-only check cannot prove that the controller implements the motion commands.

## First live session

**This command can move the physical arm.** Follow the installation's risk assessment and the user manual for your EC model. Verify the active remote tool, TCP, payload, protective limits, safeguards and accessible physical emergency stop. Clear the entire arm and tool workspace, stay outside it and ensure no other program or client can command the robot. See the [Elite EC safety I/O guidance](https://uploads.unchainedrobotics.de/media/file_upload/EC_UserManual_EC63_A1_Ver3.4.2_bec55409.pdf#page=123) and [robot safeguarding guidance](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4).

Use your normal pendant procedure to prepare the controller. The driver requires Remote mode, stopped state at startup, synchronized motors, enabled servos, enabled collision detection and no active collision or emergency stop. It never changes mode, synchronizes motors, powers servos, clears alarms or changes safety settings. Confirm the read-only check passes before proceeding.

```sh
elite-ec teleop --ip "$EC_IP" --live
```

Use the same release, center and hold sequence as in the preview. Start with a small single-axis deflection and verify direction and stopping before trying other axes. Release button 0 to request a stop. Exit with Ctrl-C. Use the physical emergency stop in an emergency. The mouse button, software travel guards and timed commands have no safety rating.

| Default | Behavior |
| --- | --- |
| 30 Hz | Target loop frequency. Each movement requires fresh feedback and readiness checks. |
| 20 mm/s and 3°/s | Independent caps on the translation and rotation vector magnitudes, including diagonal input. |
| 50 mm and 10° | Travel guards relative to the TCP pose at connection. Near a guard the session ends, allowing for a nominal braking margin. Reconnecting sets a new origin. |
| 80 ms | SpaceMouse plugin zeros stale axes. Centering the puck or releasing the button requests `stopl` if moving. |
| 100 ms | Requested duration of each `moveBySpeedl` command. Late feedback or a missed renewal ends the session. Actual stopping time also depends on the controller, acceleration and communication. |

If a command fails, check the pendant and the physical arm. The driver attempts to stop its own motion, closes the session and never retries a move automatically. A lost network connection can prevent a stop request from reaching the controller. There is no collision planner, singularity avoidance or joint-speed guarantee in this plugin.

## Standard LeRobot command

The shorter launcher above adds a velocity readout. The stock command also works through plugin discovery. This example is read-only.

```sh
lerobot-teleoperate \
  --robot.type=elite_ec --robot.ip="$EC_IP" --robot.enable_motion=false \
  --teleop.type=spacemouse --teleop.adapter.mode=eef \
  --teleop.use_gripper=false --teleop.deadzone=0.12 \
  --teleop.require_enable_button=true --teleop.enable_button=0 \
  --teleop.input_timeout_s=0.08 --fps=30
```

After commissioning, changing `--robot.enable_motion` to `true` permits motion. Keep the enable button flags. Use `--robot.max_linear_mm_s` and `--robot.max_angular_deg_s` to lower speeds. The connection-relative guards are `--robot.max_travel_mm` and `--robot.max_rotation_deg`. The SpaceMouse plugin exposes axis and sign settings, for example `--teleop.x_sign=-1`. Always preview axis changes first.

## How the mapping works

- Observations include `joint1.pos` through `joint6.pos` in degrees and the current tool pose in the base frame. `ee.x/y/z` use meters and `ee.wx/wy/wz` form a rotation vector in radians. The driver uses a synthetic `poseMul` calculation to identify the controller's Rx/Ry/Rz convention without moving the arm. An unrecognized result blocks connection.
- The SpaceMouse adapter supplies a boolean `enabled` and six target pose values relative to each fresh observation. It adds translation along base axes and composes rotations in the tool frame. The driver converts the difference to a base-frame velocity using a gain of 10 per second and the shortest relative rotation. It assumes the EC interprets the six speed components in base axes. Confirm this on your controller.
- The SDK's `Robot.execute()` handles command dispatch. The plugin extends its transport with timeouts, full newline-delimited replies, response ID checks and a command allowlist. Only live sessions permit `moveBySpeedl` and `stopl`. The client never queues a path.

## Fresh installation and tests

Tested on macOS with Python 3.12, LeRobot 0.7.0, elite-ec-sdk 0.0.2, lerobot-teleoperator-spacemouse 1.1.1 and pyspacemouse 2.1.0. For Linux, use the [Ubuntu guide](docs/ubuntu.md). On macOS, install HIDAPI with `brew install hidapi` and run the following commands with [uv](https://docs.astral.sh/uv/getting-started/installation/).

```sh
uv venv --python 3.12
uv pip install -e '.[dev]' 'lerobot==0.7.0' 'pyspacemouse==2.1.0'
source .venv/bin/activate
pytest -q
ruff check .
ruff format --check .
```

Tests use only the loopback network interface and synthetic mouse input.
