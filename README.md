# Vision-Guided Robotic Arm for Tic-Tac-Toe

**CMPUT 312 — Introduction to Robotics | University of Alberta | Fall 2026**

## Project Overview

This low-cost, vision-guided manipulation platform uses a robotic arm to play physical tic-tac-toe. The robot plays red X and the human plays blue O. Minimax selects a cell for each robot move. With operator approval, the arm picks up an X from the fixed Feeding Point and places it in the selected cell.

An overhead camera reads the board and verifies moves. The host builds routes from saved Teach & Replay positions, validates them with a calibrated kinematic model and sends commands to an ESP32-S3.

## Table of Contents

- [Project Overview](#project-overview) · [Key Features](#key-features) · [System Architecture](#system-architecture)
- [Hardware](#hardware)
  - [Hardware Components](#hardware-components) · [Arm Geometry](#arm-geometry) · [Servo Configuration](#servo-configuration) · [Wiring and Power](#wiring-and-power)
- [Software Implementation](#software-implementation)
  - [Kinematics and Joint Calibration](#kinematics-and-joint-calibration) · [Computer Vision](#computer-vision) · [Experimental Visual Servoing](#experimental-visual-servoing) · [Motion Control](#motion-control)
  - [Teach & Replay](#teach--replay) · [Tic-Tac-Toe Game Engine](#tic-tac-toe-game-engine) · [ESP32 Firmware and Serial Communication](#esp32-firmware-and-serial-communication)
- [Graphical User Interface](#graphical-user-interface) · [Installation](#installation)
  - [ESP32 Deployment](#esp32-deployment) · [Camera Compatibility](#camera-compatibility)
- [Usage](#usage) · [Configuration and Calibration](#configuration-and-calibration) · [Repository Structure](#repository-structure)
- [Evaluation and Verification](#evaluation-and-verification) · [Design Evolution and Limitations](#design-evolution-and-limitations)
- [Safety](#safety) · [Contributors](#contributors)

## Key Features

- Tkinter interfaces for play, joint and Cartesian control, and persistent Teach & Replay poses.
- Per-joint PWM calibration, analytical forward and inverse kinematics, and offline joint-limit and clearance checks.
- ArUco tracking, piece and feeder detection, minimax move selection and full-board verification.
- Automatic pick-and-place sequences and synchronized trajectories with configurable speed and acceleration.
- Custom MicroPython firmware with a USB serial interface for motion commands and status.
- Experimental overhead and wrist-camera visual servoing for pickup alignment outside the game.

## System Architecture

The ESP32-S3 generates pulse-width modulation (PWM) trajectories. Taught movements run open loop. The game uses camera feedback to verify the board after each placement.

```text
Board and Feeding Point <--------------------------------------------------------+
   |                                                                             |
   v                                                                             |
Overhead camera --> OpenCV board and feeder recognition                          |
                       | observations and move verification                      |
                       v                                                         |
Tkinter game view <--> Game controller <--> Game rules and minimax               |
                       | authorized cell                                         |
                       v                                                         |
Tkinter pose tools --> Teach & Replay --> Pick-and-place sequence                |
                                            |                                    |
                                            v                                    |
Cartesian controls --> Calibrated IK ---> Path checks <-- Joint calibration + FK |
                                            |                                    |
                                            v                                    |
Manual joint controls ------------------> Desktop serial client                  |
                                            | commands   ^ state                 |
                                            v            | USB serial            |
                                         ESP32-S3 (MicroPython)                  |
                                            | I2C                                |
                                            v                                    |
                                         PCA9685 --> Six servos -----------------+
```

Manual joint commands reach the [serial client](robot/client.py) directly, bypassing Cartesian and replay path checks.

## Hardware

### Hardware Components

| Component | Project setup |
| --- | --- |
| Arm | diymore ROT3U aluminum arm with five positioning joints and a gripper |
| Actuators | Two MS24 and four MG996R servos |
| Controller | ESP32-S3 development board and PCA9685 12-bit PWM driver |
| Power | Separate 6 V servo supply |
| Overhead camera | Fixed FireWire camera covering the board and Feeding Point |
| Wrist camera | USB camera mounted on the gripper for alignment experiments |
| Playing area | 3 × 3 board with 58 mm cells, four ArUco markers, red X pieces with orange handles and blue O rings |
| Host | Computer with a graphical desktop, camera interfaces and USB serial |

### Arm Geometry

The arm frame originates at the base axis on the table. +X points toward the board center, +Y left and +Z up. The tool center point (TCP) lies midway between the gripper pads.

| Measured dimension | Value |
| --- | ---: |
| Base height (table to shoulder axis) | 116 mm |
| Upper arm, shoulder to elbow | 104 mm |
| Forearm, elbow to wrist pitch | 100 mm |
| Wrist-pitch axis to TCP | 166 mm |
| Lateral TCP offset to the right, looking outward along the arm | 10.3 mm |

At zero, the base faces +X and the links and tool extend horizontally. Use the [reference pulses](config/geometry_config.py) only as angle origins. The S5 reference (2031 µs) exceeds its 1500 µs command limit.

### Servo Configuration

| Servo | Joint | Model | PCA9685 channel |
| --- | --- | --- | ---: |
| S1 | Base | MS24 | 0 |
| S2 | Shoulder | MS24 | 2 |
| S3 | Elbow | MG996R | 4 |
| S4 | Wrist pitch | MG996R | 6 |
| S5 | Wrist roll | MG996R | 8 |
| S6 | Gripper | MG996R | 10 |

The [firmware](esp32/servo_config.py) uses I²C bus 0 at 100 kHz, address `0x40`, prescale 121 and a measured PWM frequency of 50 Hz. The trajectory update period is 20 ms.

### Wiring and Power

| ESP32-S3 | PCA9685 |
| --- | --- |
| 3.3 V | VCC |
| GND | GND |
| GPIO 8 | SDA |
| GPIO 9 | SCL |

VCC supplies [logic power](https://learn.adafruit.com/16-channel-pwm-servo-driver/hooking-it-up) to the PCA9685. Connect the separate 6 V servo supply to V+ and its return to shared GND. USB carries deployment and serial traffic between host and ESP32-S3.

## Software Implementation

### Kinematics and Joint Calibration

[Joint calibration](robot/joint_calibration.py) converts between pulse widths and angles by piecewise-linear interpolation. S1–S5 each have two measured points. S3–S5 allow bounded extrapolation. The model restricts each curve to the controller’s pulse limits, subtracts the reference angle and applies the joint direction. Angles are estimates from commanded pulses. The servos provide no angle feedback.

[Forward kinematics (FK)](robot/kinematics.py) projects the links into the vertical arm plane, rotates by base yaw and adds the lateral TCP offset. Tool pitch is the sum of the S2–S4 angles. S5 sets roll.

An empirical correction models sag separately from link geometry. FK subtracts 0, 4 and 17 mm from TCP height at arm-frame X = 81, 139 and 197 mm respectively, interpolating between rows and clamping beyond them. Inverse kinematics (IK) adds this height back.

Given XYZ, pitch and optional roll, IK removes the tool offset and solves both elbow branches by the law of cosines. It ranks feasible solutions by squared angular travel from the current pose. [Cartesian control](gui/cartesian_control.py) selects the first solution that passes clearance checks and verifies the starting pulses again before moving.

### Computer Vision

The [OpenCV tracker](vision/tracker.py) fits a homography from ArUco corners to [board coordinates](vision/board.py). Game readings require a current fit, all four `DICT_4X4_50` markers (IDs 0–3) and the full grid in view. Board X runs from tag 0 toward 1 and Y toward 2. The center maps to (139, 0) mm in arm coordinates.

| [Recognition stage](vision/feeding.py) | How it works |
| --- | --- |
| Board | HSV masks identify red crosses with orange handles. The [camera model](vision/camera.py) compensates for the 20 mm handle height. Blue ring detection checks shape and opening. |
| Feeding Point | The detector compares a 24 × 24 color sample of the region of interest (ROI) with an empty reference, checks for one X and rejects motion or excessive border changes. |
| Stability | Board and feeder readings require four consecutive matches. The controller ignores duplicate timestamps, resets on frame gaps and rejects frames older than one second. |

#### Experimental Visual Servoing

The [overhead approach](vision/overhead_pickup.py) estimates gripper XYZ from tag 4’s pose or by projecting its camera ray onto an estimated height plane. It checks height and tilt before applying bounded XY corrections.

[Wrist alignment](gui/wrist_servo.py) learns a pickup pixel and a local 2 × 2 inverse image Jacobian from two independent jogs. It rotates this pixel-to-XY mapping with base heading and rechecks the handle center after each correction.

### Motion Control

Synchronized joints share the longest computed move duration. Each follows the quintic progress curve `10t³ − 15t⁴ + 6t⁵` over normalized time `0 ≤ t ≤ 1`. Defaults are 500 µs/s for pulse speed and 1500 µs/s² for acceleration. The TCP path can curve.

The host checks S6 pulse limits and recursively subdivides joint paths to verify at least 10 mm of modeled table clearance at S2–S4 and the TCP. [Transit checks](robot/pick_place.py) sample 25 points per segment for a minimum TCP height of 43 mm over the grid and its 30 mm margin.

[Replay](gui/teach_replay.py) checks all six reported pulses at completion, then waits for settling. A 20-second move timeout triggers cancellation. **Park & Disable PWM** verifies the park target and path, moves all six servos together, waits one second and disables PWM.

### Teach & Replay

Each [saved pose](data/teach_replay/poses.json) stores settled commands for S1–S5. Independent S6 control lets the arm revisit a waypoint with empty jaws or a piece in hand.

| Position type | Count | Purpose |
| --- | ---: | --- |
| Cell Hover | 9 | Approach and retreat above a cell |
| Cell Grasp | 9 | Pick up or release at the cell |
| Feeding Hover | 1 | Approach and lift above the feeder |
| Feeding Grasp | 1 | Close around the X handle |
| Safe Transit | 1 | Common waypoint between locations |
| Observation Pose | 1 | Leave the board visible for verification |
| Total | 22 | |

The [route generator](robot/teach_replay.py) builds each game placement from these steps.

```text
Observation Pose
  -> Safe Transit -> open -> Feeding Hover -> Feeding Grasp
  -> firm grip -> back off to hold -> Feeding Hover -> Safe Transit
  -> Cell Hover -> Cell Grasp -> release -> Cell Hover
  -> Safe Transit -> Observation Pose
```

The [gripper](robot/gripper.py) opens at 1100 µs, closes at 1600 µs and backs off to 1585 µs for transport. Replay waits 0.4 s at Grasp and after firm closure, and 0.3 s after opening.

Teaching accounts for local sag. Moving the board, feeder or base can invalidate these poses even when tracking succeeds. Recheck them after mechanical changes.

### Tic-Tac-Toe Game Engine

The [rules engine](robot/physical_game.py) stores nine row-major entries (`''`, `X` or `O`). It checks eight winning lines, then tests for a full-board draw. X moves first. Minimax caches up to 6,000 board-and-turn evaluations. Weighting terminal scores by `1 + empty cells` favors earlier wins and later losses. Ties favor the center, then corners, then edges.

The [game controller](gui/physical_game.py) maintains separate committed, observed and expected boards.

1. Preflight checks the path to Observation Pose and all nine game routes. Play starts on a stable empty board. Each placement requires one X at the feeder, an unchanged board and operator authorization.
2. After returning to Observation Pose, the controller discards old frames. It commits X only if the entire stable board matches the expected result within eight seconds. A timeout stops play. The feeder must show a stable Empty reading before another X.
3. Only one empty cell may change to O. After an invalid move, restore the previous pieces and leave exactly one new O to continue.

### ESP32 Firmware and Serial Communication

The [client](robot/client.py) probes the [MicroPython bridge](esp32/serial_bridge.py) over USB serial at 115200 baud. Commands are space-separated UTF-8 text terminated by CR or LF. Each reply is an `@`-prefixed JSON array followed by LF, such as `@["sync","done"]`.

| Host command | Bridge behavior |
| --- | --- |
| `hello2`, `joint id` | Advertise capabilities, then return each requested servo’s settings and pulse |
| `enable id us`, `move id us` | Apply the first pulse immediately or ramp an enabled servo to a target |
| `sync` + five starts + five targets | Check S1–S5 starting pulses and limits, then report `moving` and `done` |
| `pose` | Return all six pulses in a `p` frame. Individual `s` frames report motor ID, pulse and busy flag |
| `hold` | Cancel active and queued motion while retaining the current pulses |
| `off id`, `stop` | Disable one channel or cancel motion and disable all channels |
| `park` + six starts + six targets | Verify the requested park pose and run the parking sequence |

The [PCA9685 driver](esp32/servo_driver.py) initializes all configured outputs to off (`null`). It converts pulse widths to ticks at 4096 counts per period and writes channel registers over I²C.

## Graphical User Interface

| Tkinter window | Controls |
| --- | --- |
| [Physical Tic-Tac-Toe](gui/game_view.py) | Camera preview, board state, planned cell, turn prompts, placement authorization and results |
| [Robot Arm Control](gui/robot_control.py) | Serial connection and log, joint sliders in µs or calibrated degrees, Cartesian targets, wrist tools and parking |
| [Teach & Replay](gui/teach_replay.py) | Teach or overwrite poses, replay a position, configure the feeder, validate routes and test transfers |

**Advanced…** opens both control windows. From manual mode, select **Open controls** for Teach & Replay or **Game View** for play. Once connected, use **Calculate IK** before **Move to Target**.

## Installation

Use Python 3.10+ with Tkinter, Tcl/Tk and a graphical display. Release verification used Python 3.13 on Windows. [Dependencies](requirements.txt) include NumPy, OpenCV with ArUco, pySerial and mpremote.

```bash
git clone https://github.com/ruslanku/vision-guided-tic-tac-toe.git
cd vision-guided-tic-tac-toe
python -m venv .venv
```

Activate the environment for your shell.

**Windows PowerShell**

```powershell
.\.venv\Scripts\Activate.ps1
```

**Linux or macOS (Bash or Zsh)**

```bash
source .venv/bin/activate
```

Install the packages and launch the game window without hardware.

```bash
python -m pip install -r requirements.txt
python -m gui.robot_control
```

The `--advanced` option opens manual controls first.

```bash
python -m gui.robot_control --advanced
```

### ESP32 Deployment

Start with MicroPython installed on the ESP32-S3. Close serial monitors and the GUI, support the arm and clear its path. Replace `COM10` with the board’s port.

```bash
python scripts/upload_esp32.py --port COM10
```

The [uploader](scripts/upload_esp32.py) uses mpremote to create `/robot_arm/` and copy the bridge, driver and settings. On connection, the client can launch the bridge from the MicroPython prompt.

### Camera Compatibility

The saved reference uses index `300` at 640 × 480. The tested Windows OpenCV build did not list the FireWire/DC1394 backend. Use a compatible driver and build, or switch cameras, verify the board mapping and recapture the empty feeder reference.

## Usage

Follow the [operator guide](docs/teach-replay-game.md) for teaching, diagnostics and recovery.

1. With the robot disconnected, check Teach & Replay for `9/9 cells taught`, a ready Feeding Point, Safe Transit and Observation Pose. Run **Validate game routes**, **Validate feeding routes** and **Validate all taught routes**.
2. Teach & Replay opens the saved camera automatically when available. To switch, stop capture, edit **Overhead camera** and select **Start camera**. Check each cell with individual pieces. The GUI’s top left is (0, 0). Test the feeder with one X (Empty → Piece detected → Empty).
3. Support the arm, select the port and choose **Connect**. Check each pulse first. **Enable** applies it immediately. **Live sliders** is on by default. Once all six channels settle, use **Dry Run to Pose** for Observation Pose. The offline reports omit this initial path.
4. Clear the board, select **Start Game** and approve the move to Observation Pose after checking clearance. Load one X, withdraw your hands, check the target and select **Confirm work zone clear**. Confirm the dialog. Place one O on **Your turn**. Repeat until the game ends.

## Configuration and Calibration

Settings reflect the team’s hardware. Back up both demonstration files before reteaching.

| File | Purpose and when to revisit |
| --- | --- |
| [config/geometry_config.py](config/geometry_config.py) | Remeasure links, TCP offsets, joint references and height loss after mechanical changes. |
| [config/joint_calibration.json](config/joint_calibration.json) | Recheck pulse and angle pairs after replacing or remounting a servo. |
| [config/gripper_calibration.json](config/gripper_calibration.json) | Check release, touch and firm pulses against the jaws and piece handle. |
| [config/calibration_config.py](config/calibration_config.py) | Experimental fit settings and optional Cartesian correction filename. No fitted correction is bundled. |
| [config/motion_config.py](config/motion_config.py) | Review piece dimensions, transit margins, grip backoff and settling times for a new payload. |
| [config/vision_config.py](config/vision_config.py) | Check camera height, color thresholds, marker sizes, cell scale and board-to-arm axes. |
| [config/board_layout.json](config/board_layout.json) | Update marker corner coordinates in board millimeters if the printed layout changes. |
| [esp32/servo_config.py](esp32/servo_config.py) | Check wiring, limits, trajectory settings and park pulses. Redeploy after edits. |
| [data/teach_replay/poses.json](data/teach_replay/poses.json) | Version 4 positions. Use **Teach / Overwrite** with settled joints, then revalidate routes. |
| [data/teach_replay/feeding_roi.json](data/teach_replay/feeding_roi.json) | Camera, frame size, rectangle and empty background. Use **Set empty feeding ROI…** after reframing. |

## Repository Structure

```text
vision-guided-tic-tac-toe/
├── config/             Arm, motion, camera and calibration settings
├── data/teach_replay/  Taught positions and empty feeder reference
├── docs/               Operator guide
├── esp32/              MicroPython bridge, servo driver and settings
├── gui/                Tkinter windows and controllers
│   └── robot_control.py    Desktop entry point
├── robot/              Kinematics, game rules, routes and serial client
├── scripts/
│   └── upload_esp32.py     Firmware deployment
├── vision/             Tracking, recognition and alignment
├── requirements.txt    Desktop dependencies
└── README.md
```

## Evaluation and Verification

Pre-publication checks used simulated devices and offline models. The route validators are included. The test suite is excluded.

| Verification | Result |
| --- | --- |
| Retained unit tests | 253/253 |
| Teach & Replay and Physical Tic-Tac-Toe tests | 49/49, subset of the 253 |
| Feeding routes from Safe Transit | 9/9 |
| Game routes from Observation Pose | 9/9 |
| Directed board-to-board routes | 72/72 |
| Saved positions preserved and loaded | 22/22 |
| Python compilation | 42/42 |
| GUI initialization | Passed for all three windows in both startup modes |

The team demonstrated joint and Cartesian control, four-marker tracking and taught pick-and-place on hardware. The software implements the full game workflow. The team did not demonstrate a complete autonomous game on hardware or reliable closed-loop visual servoing.

## Design Evolution and Limitations

The original design adapted the board mapping from ArUco observations. An XYZ prototype used tag 4 and a local 3 × 3 Jacobian for S1–S3. It applied the pseudoinverse correction `Δq = α J⁺(p* − p)` and updated the Jacobian with Broyden’s method. The released overhead approach corrects XY.

Backlash and PWM quantization could suppress small corrections. Without joint feedback, the controller missed those errors. Model inaccuracies, uncertain depth from the 18 mm tag and intermittent wrist detection hindered convergence. The proposal anticipated Teach & Replay as a fallback. Repeating the same approach at each fixed location helps take up backlash consistently.

## Safety

- Use separate servo power and a shared ground. Support the arm and verify its physical pose before enabling PWM.
- Supervise every move. Validate routes offline and inspect the path for people, cables and obstacles. Software limits and modeled clearance cannot guarantee mechanical safety.
- During replay, **Stop** requests a hold and leaves PWM active. Disconnecting can also leave PWM active. **Disable all PWM** stops the signals while servo power stays connected. Follow the lab’s emergency-stop procedure.

## Contributors

This team project for CMPUT 312 at the University of Alberta uses Robert Polishchuk’s joint calibration in the kinematic model.

| Contributor | GitHub |
| --- | --- |
| Ruslan Kurbanov | [ruslanku](https://github.com/ruslanku) |
| Robert Polishchuk | [rpolishchuk3](https://github.com/rpolishchuk3) |
| Vlad Marchenko | [vmarchen228](https://github.com/vmarchen228) |
