# Vision-Guided Robotic Arm for Autonomous Tic-Tac-Toe

**CMPUT 312, University of Alberta, Fall 2026**

## Project overview

We set out to build a reusable vision-guided pick-and-place system for a low-cost arm. Tic-tac-toe gave us a way to test whether it could recognize a human move, choose a response and place a piece on a physical board.

We demonstrated physical pick-and-place using **Teach & Replay**. The game software requires an operator to supply each X and authorize its placement. We did not demonstrate a complete autonomous game.

## Hardware

| Component | Project setup |
| --- | --- |
| Arm | diymore ROT3U with five joints and a gripper. [Firmware settings](esp32/servo_config.py) specify MS24 for S1–S2 and MG996R for S3–S6. |
| Control | ESP32-S3 running MicroPython, USB serial, PCA9685 pulse-width modulation (PWM) driver over I²C and a separate servo supply |
| Cameras | Fixed overhead FireWire camera for board tracking and a wrist-mounted USB camera for alignment experiments |
| Playing area | 3 × 3 grid with 58 mm cells, four ArUco markers (IDs 0–3), red X pieces with orange handles, blue O rings and a fixed Feeding Point |

## Original approach

We measured the arm geometry and calibrated the relationship between pulse width and angle for each joint servo. Forward kinematics estimated the gripper pose from joint commands. Inverse kinematics calculated joint targets for a requested Cartesian pose.

For adaptive board calibration, the overhead camera used four ArUco markers to update the mapping from pixels to board coordinates. A fifth marker on the gripper supplied XYZ estimates for visual servoing. The controller used a local Jacobian to convert position errors into joint corrections. For fine XY alignment, the wrist camera measured the offset between the orange handle and a taught pickup pixel.

## Challenges and design adaptation

After the base reversed direction, roughly four consecutive 2 mm corrections produced little or no motion because of backlash. Limited PWM resolution also caused small adjustments to round to the same output. Without joint angle feedback, these missed movements distorted the controller’s estimate of how the arm responded.

The 18 mm gripper marker gave unreliable depth estimates. In one trial, the wrist camera showed the handle but the detector missed its centre in all seven frames. An offline comparison of inverse kinematics targets with taught points showed a root mean square error of 38 mm. Grasping required about 3 mm accuracy. A floating driver enable pin, I²C faults, merged serial messages and stale firmware also delayed integration.

Our proposal included two fallback strategies for these problems. We could store a taught pose for each cell or use a per-cell correction table for open-loop placement. We chose taught poses because nine fixed cells and one Feeding Point made repeatability more important than accuracy at arbitrary positions. Teaching joint commands at each location captured the arm’s sag. Repeating the same approach paths helped take up backlash consistently.

## Final implementation

The game uses the overhead camera to track the board, detect pieces and verify moves. Teach & Replay replaces continuous camera corrections with saved motion sequences. **Moving the board can invalidate the taught poses even when tracking succeeds.**

The [22 saved poses](data/teach_replay/poses.json) include Hover and Grasp for each of nine cells, Feeding Hover, Feeding Grasp, Safe Transit and Observation Pose. Each stores five pulse widths for S1–S5. The [gripper calibration](config/gripper_calibration.json) controls S6 separately.

1. The software checks for a stable view of an empty board at Observation Pose. X plays first. Minimax selects the robot’s cell.
2. The operator loads a red X at the Feeding Point. Once the camera detects the X and the area is clear, the operator selects **Confirm work zone clear**.
3. The software checks joint limits and modelled clearance. It then commands the arm to pick up the X, place it via Safe Transit and return to Observation Pose.
4. The game accepts X when fresh, stable frames match the entire expected board. It accepts exactly one new blue O in an empty cell on the human’s turn.

## Results and limitations

| Final presentation | Outcome |
| --- | --- |
| Demonstrated on hardware | Joint, Cartesian and Teach & Replay control through the GUI, pick-and-place with taught PWM poses, four-marker board tracking, servo calibration and a measured kinematic model |
| Not achieved by the final presentation | A complete autonomous human-versus-robot game, reliable XYZ visual servoing and reliable wrist-camera pickup alignment |

The available measurements do not establish whether we met the proposed targets for positioning accuracy, move time or pick-and-place success rate.

### Software verification

| Release check | Result |
| --- | --- |
| Retained unit tests | 253/253 passed |
| Teach & Replay and Physical Tic-Tac-Toe tests with simulated hardware | 49/49 passed, included in the 253 |
| Offline feeding routes from Safe Transit | 9/9 passed |
| Offline game routes from Observation Pose | 9/9 passed |
| Directed board-to-board transfers | 72/72 passed offline |
| Saved PWM positions | 22/22 preserved and loaded |
| Python compilation | 42/42 files compiled |
| GUI initialization | All three windows opened in both startup modes |

These checks used simulated devices and offline models. They do not establish physical positioning accuracy or successful execution of a complete physical game.

## System architecture and repository structure

The Python desktop application interprets camera frames, selects moves and validates routes. It sends commands over USB serial to the ESP32, which synchronizes the servos through the PCA9685.

| Location | Role |
| --- | --- |
| [gui/](gui/) | Tkinter game view, joint and Cartesian controls, Teach & Replay and wrist tools |
| [vision/](vision/) | OpenCV board tracking, piece recognition and Feeding Point detection |
| [robot/](robot/) | Kinematics, route validation, game rules, motion sequences and serial client |
| [esp32/](esp32/) | MicroPython serial bridge, synchronized servo motion and PWM limits |
| [config/](config/) | [Board layout](config/board_layout.json), [joint calibration](config/joint_calibration.json), gripper settings and arm geometry |
| [data/teach_replay/](data/teach_replay/) | Taught poses and [empty feeding reference](data/teach_replay/feeding_roi.json) |
| [scripts/](scripts/) | ESP32 deployment with mpremote |
| [docs/](docs/) | Operator guide for setup, teaching, play and recovery |

## Installation and usage

The desktop needs Python with Tkinter, Tcl/Tk and a graphical display. We verified the release on Windows with Python 3.13. From the project root, create a virtual environment.

```sh
python -m venv .venv
```

Activate it with `.\.venv\Scripts\Activate.ps1` in PowerShell or `source .venv/bin/activate` in Bash. Install the [dependencies](requirements.txt) and start the GUI.

```sh
python -m pip install -r requirements.txt
python -m gui.robot_control
```

**Physical Tic-Tac-Toe** opens without a robot connection. **Advanced…** opens the joint and Teach & Replay controls and attempts to start the overhead camera using the saved index. Use `python -m gui.robot_control --advanced` for manual controls first.

**Camera.** The saved reference expects index `300` at 640 × 480. The tested Windows OpenCV build did not list the FireWire backend. Use compatible drivers and an OpenCV build with FireWire support, or select another camera and save a matching empty reference.

**ESP32.** The board must already run MicroPython. Before uploading, close the GUI and serial monitors, support the arm and clear its travel. Replace `COM10` with the board’s port. The [uploader](scripts/upload_esp32.py) uses mpremote to copy the firmware to `/robot_arm/`.

```sh
python scripts/upload_esp32.py --port COM10
```

Follow the [operator guide](docs/teach-replay-game.md) to verify the setup and dry-run routes before motion. Cell (0, 0) is at the top left of the GUI grid. The camera view may be rotated. Once all six channels are enabled and settled, clear the board, check the live overhead view and select **Start Game** to begin preflight checks.

**Stop** requests a hold during replay and leaves PWM active. **Disable all PWM** is a separate command. Software checks cannot guarantee physical clearance. Keep the arm supervised and follow the lab’s emergency-stop procedure.

## Contributors

Vlad, Ruslan and Robert developed this project for CMPUT 312 at the University of Alberta. The kinematic model uses Robert’s joint calibration.
