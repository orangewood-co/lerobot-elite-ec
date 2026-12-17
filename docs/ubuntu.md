# Test the Elite EC on an Ubuntu PC

Run these commands in Bash on the PC connected to the robot. Connect the SpaceMouse or its USB receiver to that same PC. You can complete the installation and offline tests before connecting the robot.

**Steps 1–5 send no motion commands.** The first live test is separate. The instructions target x86-64 Ubuntu with Python 3.12. Other Linux distributions need their equivalents of the Ubuntu packages below.

## 1. Copy and clone the project

Copy `elite-ec-lerobot.bundle` to the PC's Downloads folder using a USB drive or file share. The [Git bundle](https://git-scm.com/docs/git-bundle) contains the committed source, tests, documentation and history. The first installation also needs internet access for Python and system packages. If the robot LAN is isolated, install everything before switching networks.

```bash
sudo apt update
sudo apt install git pipx libhidapi-dev libhidapi-hidraw0 usbutils iproute2
cd "$HOME"
git clone -b main "$HOME/Downloads/elite-ec-lerobot.bundle" elite-ec-lerobot
cd elite-ec-lerobot
git log -1 --oneline
```

If you already cloned the repository, use that directory and skip the clone command. Create a fresh environment on the PC. A macOS virtual environment cannot run on Linux.

## 2. Install once

If `uv --version` already works, skip the first two commands. [uv](https://docs.astral.sh/uv/getting-started/installation/) can download Python 3.12. The [CPU build of PyTorch](https://docs.astral.sh/uv/guides/integration/pytorch/#the-uv-pip-interface) is sufficient for teleoperation.

```bash
pipx install uv
export PATH="$HOME/.local/bin:$PATH"
uv venv --python 3.12
source .venv/bin/activate
uv pip install --torch-backend=cpu -e '.[dev]' 'lerobot==0.7.0' 'pyspacemouse==2.1.0'
uv pip check
```

In a new terminal, return to the project and reactivate the environment.

```bash
cd "$HOME/elite-ec-lerobot"
source .venv/bin/activate
```

## 3. Verify the installation without hardware

```bash
python -m pytest -q
elite-ec demo
```

The tests use a loopback controller and simulated SpaceMouse reports. All should pass. The demo should show a +10.00 mm/s X request and a −2.86°/s Z twist, then finish at `LOCKED` with six zeros. Resolve any failures before continuing.

## 4. Check the physical SpaceMouse

```bash
pyspacemouse --list-connected
elite-ec teleop
```

The launcher should display `OFFLINE`. Release both buttons, let the puck center, then press and hold button 0. Wait for `ENABLED` before moving the puck. Try one direction at a time. Release the button and confirm the display returns to `LOCKED` with all six values at zero. Press Ctrl-C to exit. If you use the second button, consistently add `--button 1` to every `elite-ec teleop` command.

### If the mouse is missing or access is denied

Check the USB connection using `lsusb`. Close any other application holding the mouse. If Linux lists it but your desktop user cannot open it, identify its vendor and product IDs. For example, a receiver shown as `256f:c652` has vendor `256f` and product `c652`.

Use `sudoedit /etc/udev/rules.d/50-elite-ec-spacemouse.rules` to add the following line. **Replace both example IDs with the ones from your device.**

```text
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="256f", ATTRS{idProduct}=="c652", TAG+="uaccess"
```

Run `sudo udevadm control --reload-rules`, unplug and reconnect the mouse, and repeat step 4 as your normal user. This rule is for the active desktop session. For an SSH-only setup, see [PySpaceMouse's Linux permissions guide](https://spacemouse.kubaandrysek.cz/troubleshooting/#linux) for group-based access.

## 5. Check the EC over Ethernet without moving it

Use the controller IP you normally supply to EliteEC-SDK. Replace the example below. If you already know the SDK works from this PC, keep its network settings.

```bash
export EC_IP=192.168.1.200
ip route get "$EC_IP"
elite-ec check --ip "$EC_IP"
```

Check that the route uses the intended wired interface and source IP. The default port is TCP 8055. The check reads the software version, mode, state, joint angles, TCP pose and controller readiness. It requires no SpaceMouse. Compare the active remote tool and pose with the pendant. The reported rotation vector is in radians and can differ numerically from the pendant's Euler angles.

If the check passes, preview with real feedback.

```bash
elite-ec teleop --ip "$EC_IP"
```

Confirm the heading says `READ-ONLY`. Repeat the button and axis check from step 4. The displayed numbers are requested velocities. The robot should stay stationary. Exit with Ctrl-C.

| Symptom | What to check |
| --- | --- |
| `elite-ec: command not found` | Activate the environment in step 2. Run `command -v elite-ec` and check that it points into this project's `.venv/bin`. |
| Timeout or connection refused | Compare the wired route and address with the pendant. On a direct cable, the PC needs its own unused address in the controller's subnet. Check access to TCP 8055. |
| A readiness check fails | Read the specific failed check and the pendant status. Follow the site's normal startup procedure. The plugin does not change mode, power servos, synchronize motors or clear faults. |
| Unsupported method or unknown orientation | Record the software version, failed method and error. Check the controller's socket manual before attempting motion. |
| Feedback exceeds 100 ms | Check the wired link and controller load. A slow read cycle can prevent timely command renewal. Keep motion disabled until resolved. |

## 6. First live test

**This step permits physical movement.** Review the [live session checklist and operating limits](../README.md#first-live-session) first. Verify the installation's safeguards, tool and payload, clear the workspace, keep the physical emergency stop accessible and confirm that no other program controls the arm. A successful read-only check does not establish that the motion directions or stopping behavior are correct.

Only after completing those checks, run this command in the same terminal where you set `EC_IP`.

```bash
elite-ec teleop --ip "$EC_IP" --live
```

Start centered, hold the enable button, try one small deflection, then release the button and confirm the arm stops. Check each direction separately. Stop testing on unexpected behavior. Use the physical emergency stop in an emergency. The SpaceMouse button is a software control with no safety rating.

## Transfer later revisions

On the development computer, commit the changes on `main`, then create a new bundle from the project root.

```bash
mkdir -p dist
git bundle create dist/elite-ec-lerobot.bundle main HEAD
git bundle verify dist/elite-ec-lerobot.bundle
```

Copy the new bundle to the same Downloads location on Ubuntu. With teleoperation stopped and your working tree clean, run the following from the existing checkout.

```bash
git pull --ff-only "$HOME/Downloads/elite-ec-lerobot.bundle" main
source .venv/bin/activate
uv pip install --torch-backend=cpu -e '.[dev]' 'lerobot==0.7.0' 'pyspacemouse==2.1.0'
python -m pytest -q
elite-ec demo
```

Repeat the input and read-only checks before the next live session.
