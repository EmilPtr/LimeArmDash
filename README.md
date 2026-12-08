# LimeArmDash

The Python desktop dashboard I built to drive my [LimeArm MKII](https://github.com/EmilPtr/LimeArm-MKII) 4-DOF robotic arm: joint control, inverse kinematics, motion scripting and a live 3D view.

<img width="811" height="804" alt="image" src="https://github.com/user-attachments/assets/35e04dc4-e120-4c94-90c5-5b8b3a06576a" />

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
<img width="811" height="804" alt="image" src="https://github.com/user-attachments/assets/39d8c28f-b3cb-4803-ae44-1644010941c3" />
<img width="811" height="804" alt="image" src="https://github.com/user-attachments/assets/ef0334b2-dd06-4bf4-9b83-8fcf1f65ecc3" />
<img width="811" height="804" alt="image" src="https://github.com/user-attachments/assets/b1279866-77fe-4650-b797-b4a9c67d42c9" />

## Run notes

```bash
pip install numpy matplotlib ikpy pyserial   # inside .venv
python app.py
```

The port defaults to `/dev/ttyUSB1`. Connecting resets the board, so wait for homing to finish.

> ⚠️ Until the first telemetry arrives, every joint reads as 0°. A claw button pressed then drives the arm toward its lower limits.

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
