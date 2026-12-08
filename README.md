# LimeArmDash

Python desktop dashboard for the [LimeArm MKII](https://github.com/EmilPtr/LimeArm-MKII) 4-DOF robotic arm: joint control, inverse kinematics, motion scripting and a live 3D view.

> 📷 **Screenshot placeholder:** full dashboard window
<!-- ![Dashboard](docs/media/dashboard.png) -->

> 🎥 **Video placeholder:** dashboard and arm side by side
<!-- [![Demo video](docs/media/demo-thumbnail.jpg)](VIDEO_URL) -->

## Features

- **Joint control:** sliders and numeric entry, with a wrist position readout
- **Inverse kinematics:** command the wrist point in XYZ millimetres
- **Scripting:** run motion sequences from text files
- **3D visualizer:** measured pose (solid) against target pose (ghost); scroll to zoom
- **Absolute wrist pitch:** hold the claw at a set angle to the horizontal, with trim
- **Claw buttons:** open and close

> 📷 **Screenshot placeholders:** Joint Control · Inverse Kinematics · Script tabs
<!-- ![Joint control](docs/media/joints.png) -->
<!-- ![Inverse kinematics](docs/media/ik.png) -->
<!-- ![Scripting](docs/media/script.png) -->

## Installation

Requires Python 3 with Tkinter, and an arm running the LimeArm MKII firmware.

```bash
git clone https://github.com/EmilPtr/LimeArmDash.git
cd LimeArmDash
python -m venv .venv
source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install numpy matplotlib ikpy pyserial
python app.py
```

## Usage

1. Plug in the arm and clear its workspace. **Connecting typically resets the board, which then homes and moves.**
2. Enter the serial port (default `/dev/ttyUSB1`; detected ports are listed beside it) and click **Connect**.
3. Wait for homing to finish and the 3D view to show the arm's pose before sending commands.

> ⚠️ Until the first telemetry arrives, the dashboard reads every joint as 0°. Pressing a claw button then would drive the arm toward its lower limits.

Without a connection, the joint and IK pages still preview the target pose.

## Coordinates and limits

+Y is front and +Z is up. IK targets the **wrist point**, not the claw tip. Link lengths in `arm.urdf` are 200 mm (upper arm) and 175 mm (forearm).

| Joint | Range (°) |
|---|---|
| Base | 135 to 270 |
| Shoulder | 0 to 120 |
| Elbow | 75 to 180 |
| Wrist | 90 to 270 |

Out-of-range targets are clamped and reported, so the arm may then miss the requested XYZ point.

## Scripting

One command per line. `#` starts a comment.

| Command | Action |
|---|---|
| `move X Y Z` | Move the wrist point (mm) |
| `joint NAME DEG` | Move `base`, `shoulder`, `elbow` or `wrist` |
| `claw open` / `claw close` | Actuate the claw |
| `wrist_abs on DEG` | Hold claw pitch during later moves (0 = level) |
| `wrist_abs off` | Release the pitch hold |

`move`, `joint` and `claw` accept `timeout=<ms>` (default 3000).

```text
claw open timeout=800
move 0 250 100 timeout=4000
claw close timeout=1000
wrist_abs on 0
move 0 200 200
```

- The whole file is checked for syntax errors before anything moves.
- A move completes when measured joints are within 2° of target, or on timeout. The script continues either way.
- Wrist and claw have no feedback, so those commands wait the full timeout.
- Unreachable targets are logged and skipped.
- **Stop** holds the arm at its measured position.

Examples in `scripts/`: `example.txt`, `lift.txt` (vertical line), `sweep_y.txt` (horizontal line), `demo.txt` (pick-and-place).

## Architecture

| File | Purpose |
|---|---|
| `app.py` | Tkinter UI and 3D visualizer |
| `ik.py` | Inverse kinematics (`ikpy`), converted to joint angles |
| `arm_script.py` | Script parser and runner |
| `serial.py` | Serial protocol and background telemetry reader |
| `arm.urdf` | Kinematic and visual model |
| `test_arm_script.py` | Script tests, no hardware needed |
| `test_send.py` | Hardware smoke test: **moves the arm** |

Communication is 11-byte binary frames at 115200 baud. See the [firmware README](https://github.com/EmilPtr/LimeArm-MKII#serial-protocol) for the format.

> `serial.py` shares its name with the `pyserial` module. `app.py` and `test_send.py` work around this; custom scripts in this folder need to do the same.

## Testing

```bash
python -m unittest test_arm_script -v
```

Do not use `unittest discover`, which would also pick up the hardware script.
