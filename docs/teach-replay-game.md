# Physical Tic-Tac-Toe operator guide

Install the [desktop application and ESP32 files](../README.md) first. From the project root, launch the game with

```sh
python -m gui.robot_control
```

The demonstration already includes all 22 positions, including **Observation Pose**. There is no migration or initial teaching step for the supplied version 4 file. Back up both files in `data/teach_replay/` before changing either one.

## 1. Check the saved routes

Open **Advanced…** to display **Robot arm control** and **Teach & Replay**. If the saved feeding reference is present, the Teach & Replay window requests the overhead camera automatically. Close other camera viewers before opening it. **Stop camera** releases an active stream when the controls are idle.

With the robot disconnected, check for **9/9 cells taught**, a ready Feeding Point and saved S1–S5 values for Safe Transit and Observation Pose. Run the three reports below. These reports use the offline model, the saved poses, firmware limits and calibrated gripper. They send no motion commands.

| Control | Starting pose | Expected coverage |
| --- | --- | --- |
| **Validate game routes** beside Observation Pose | Observation Pose | 9 destinations, each with a return to Observation Pose |
| **Validate feeding routes** under Place X / New Game | Safe Transit | 9 destinations, each with a return to Safe Transit |
| **Validate all taught routes** under Board transfer diagnostics | Safe Transit | 72 directed transfers between different cells |

For a single game path, choose a **Destination / board** cell and click **Dry Run game route for selected cell**. See **Serial log** for the PWM sequence. Resolve any rejection before operating the arm. The model does not establish clearance from people, cables or nearby objects.

## 2. Check the physical setup

1. Verify that the arm base, board and Feeding Point match the taught layout. Use zero-based (row, column) coordinates. The top left is (0, 0) in the game display. Keep all four board tags, every cell and the whole feeding area in the overhead view.
2. Support the arm, check the serial port and select **Connect**. The controller may restart its bridge. Verify the physical pose and each selected pulse before enabling a channel. Wait until all six channels report settled commands. If the starting pose is unknown, stop and establish it under supervision.
3. Use **Dry Run to Pose** to check the path from the current reported PWM to Observation Pose, via Safe Transit when needed. The separate all-routes reports do not check this starting path.
4. Only after checking clearance, use **Replay…** for Observation Pose under supervision. Check that the stationary arm leaves the board and feeder accessible. Keep **Stop** in reach.
5. Before starting a game, compare the camera's **Observed** line with the physical board. Move a single blue O through the nine cells while the robot remains stationary. Check a red X separately. Confirm that each observed cell matches the intended taught cell, then clear the board.

## 3. Verify the Feeding Point

The supplied empty reference uses camera `300` at 640 × 480. The rectangle starts at pixel (496, 41) and measures 134 × 130 pixels. The stored colour reference is 24 × 24 pixels. Verify **Empty** with the feeder clear and **Piece detected** with one red X and its orange handle fully inside the region. Remove the X and wait for **Empty** again.

If the camera, resolution, framing or empty background changed, capture a new reference on your working copy.

1. Under **Place X / New Game**, stop an active camera before editing **Overhead camera**. Enter the numeric index and click **Start camera**. Wait for an unobstructed view of all four tags.
2. Remove the X and hands **before** clicking **Set empty feeding ROI…**. The dialog uses the frame captured when it opens.
3. Drag a rectangle outside the grid around the full loading position, leaving room on all sides. Click **Save empty ROI** and repeat the empty and loaded checks. Saving updates `feeding_roi.json` separately from the PWM poses.

Changing the rectangle updates detection only. If the physical loading position changes, recheck the taught Feeding Hover and Feeding Grasp poses as well.

## 4. Play

The software implements the full game workflow described below. The team demonstrated pick-and-place on the physical arm but did not demonstrate a complete autonomous game against a human.

1. Clear the board and select **Start Game** in **Physical Tic-Tac-Toe**. The app checks the current path and all nine game routes. Confirm that the work zone is clear when prompted. The arm moves to Observation Pose and the camera must confirm a stable empty board and visible Feeding Point.
2. X plays first. The game highlights the planned cell. Place one cross in the feeder in the taught orientation. Withdraw your hands, check the destination and work zone, then click **Confirm work zone clear** and confirm the dialog. This authorizes one automatic placement.
3. The arm travels via Safe Transit, picks up the X, places it at the taught destination and returns via Safe Transit to Observation Pose. The game waits for fresh, stable observations matching the full expected board before committing X. Do not load the next cross while the feeder is waiting for an empty reading.
4. On **Your turn**, place one blue O in an empty cell and remove your hand. Leave all earlier pieces where they were. If the app reports an invalid move, restore the expected pieces and leave exactly one new O. Repeat until the result appears.
5. To play again, clear the board while the arm is stationary and select **New Game**. This starts the same preflight and keeps the taught data.

## Teaching and supervised diagnostics

- **Teach a position.** With the controls idle, use the manual joint controls and wait for S1–S5 to settle. Select the correct cell and **Hover** or **Grasp**, or choose the named shared position. Use **Teach / Overwrite** and verify the displayed pulses. A cell's Grasp is also the release height for game placement. Repeat route validation after any change.
- **Replay a position.** Use the matching Hover before descending to a Grasp. A replay sends motion after confirmation. Check every new path under supervision.
- **Test one X.** In **Place X / New Game**, select an empty cell. Keep **Confirm each step** checked and choose **Dry Run**. When connected, this checks the current commanded start. For an isolated test, select **Place X** and wait for automatic detection, or use **Confirm piece manually** and **Confirm X present**. Confirm clearance, follow **Confirm step** prompts, then record **Picked** and **Placed** with **Record result**. Manual piece confirmation is for diagnostics only. Full games verify moves automatically.
- **Test a board transfer.** Under **Board transfer diagnostics**, select distinct **Pick from** and **Place to** cells. Use **Dry Run selected route** before **Pick & Place**. Keep step confirmation enabled for supervised trials. Full game placements use one work-zone confirmation per X and do not pause at each step.

## If play stops

After **Stop**, a lost connection, stale frames or a placement mismatch, inspect the actual arm, gripper, board and Feeding Point. A stopped command can leave the servos holding position. Recover under supervision, check the starting path again and begin a new game once the scene is ready. **Waiting for empty** means the previous piece was consumed and the feeder needs a stable empty reading before another cross.

Open **Serial log** in the joint window for recent messages. The app also writes local run events to `data/teach_replay/runs.jsonl`, including route validation, placement results and interruptions.
