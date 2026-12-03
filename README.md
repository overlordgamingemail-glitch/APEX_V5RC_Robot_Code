# APEX V5RC Autonomous 3-1

This standalone project teaches the robot a cup-and-pin scoring route by recording a controller-driven run on the Override field. Download to slot 1 and run it from the V5 Brain with `PROGRAM_MODE = "teach"` (the default). The menu accepts controller input immediately. This is a practice tool with its own controller menu and reset countdown.

## Teach, reset, replay

1. Put the robot on the chosen start mark and load the cup and pin. Prepare the claw and lift before recording. The left stick's vertical axis drives, the right stick's horizontal axis steers, **R1/R2** raise and lower the DR4B, **L1/L2** set the claw, and **X** toggles claw flip.
2. Press **A** to begin. Drive to the goal, lift and open the claw to score, stop, then press **A** to finish. Press **B** to discard the attempt. Teaching is limited to 30 seconds. The outriggers are commanded 0.3 seconds after the first drive input.
3. When the 30-second countdown appears, drive the robot back to the same start mark and heading, restore the lift and flip, and reload the preload. The Brain shows lift and flip error in motor degrees for runs taught in the current session. Release the sticks and mechanism controls and press **A** to confirm you are ready. The program closes or restores the claw to its recorded starting output. It replays only when the countdown expires with the robot armed; **B** cancels the countdown or replay.
4. Replay smooths the encoder path and corrects toward it using feedback from all four drive motors, both DR4B motors, and the claw-flip motor. It preserves the recording's start, end, and pneumatic checkpoints. The claw changes state only after the robot reaches the recorded encoder position within tolerance. If the robot falls too far behind or can't reach a checkpoint, replay stops.

The route is relative to the robot's starting pose. It needs the same floor, heading, lift/flip position, and preload to repeat well. Encoder feedback cannot detect wheel slip, a shifted start, or a blocked route directly. Teach the path with clearance around field elements and verify it on the field.

## Saved measurements

Press **Y** at the menu. **X** cycles through the summary, individual samples, and the Override field map. **Up/Down** move one sample; **Left/Right** move ten. **B** goes back. Samples show time, all seven motor angles relative to the start, and the commanded claw and outrigger states.

Insert a microSD card to retain the latest recording after stopping the program or rebooting. A successful save writes plain CSV to `OVR31.CSV`. Without a card or if a write fails, the Brain marks the route as memory-only. Press **Right** at the menu to use a previous recording. After restarting, restore the starting lift and flip by your setup marks before arming the saved replay.

## Override field map

The map uses the nine nominal goal centers from the official 2026–27 Override v2.1 layout. The field is nominally 12 ft square; the Appendix A element drawing uses a 140.41 in square reference. Its short and tall neutral goals are 5.77 in and 8.77 in high, respectively. Rehearse on the actual goal you plan to score on. [VEX Override Game Manual, Appendix A](https://manuals.vex.com/v5/override/v2.1/appendix-a/)

To overlay your estimated path, set `OVERRIDE_START_POSE = (x, y, heading)` and fill in `DRIVE_MOTOR_DEGREES_PER_INCH` and `TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE`. Measure the chassis center in inches from the lower-left inside corner in Appendix A's audience view. Heading 0° points toward the far edge and 90° points to the right. These settings are for the map; the teach-and-repeat mode follows encoder readings without needing them.

## Preset scoring mode

With `PROGRAM_MODE = "preset"`, the Brain checks the route settings, closes the claw around the preload, and starts the first forward move. Port B commands the outriggers to extend **300 ms after driving starts**. If the first move ends sooner, the robot waits for the deployment command before turning. It then turns left or right in place and drives the second distance. Finally, both DR4B motors raise the claw by the configured vertical distance and hold it while the claw opens. The Brain shows each step and reports a missing setting or a timeout. A movement timeout ends the scoring attempt without opening the claw. The lift and claw flip start in the position you set on the robot.

## Configure the route

Edit the settings at the top of [src/main.py](src/main.py). The project has no measured field distances or lift calibration yet. Enter positive numbers where indicated.

| Setting | What to enter |
| --- | --- |
| `FORWARD_INCHES` | Distance from the start to the turning point |
| `SIDE_INCHES` | Distance to drive after turning |
| `TURN_SIDE` | `"left"` or `"right"` from the robot's point of view |
| `TURN_DEGREES` | Chassis turn angle. Defaults to 90 |
| `LIFT_INCHES` | Vertical rise at the claw from preload height to release height |
| `DRIVE_MOTOR_DEGREES_PER_INCH` | Absolute change in a drive motor's encoder reading divided by straight-line inches traveled |
| `TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE` | Absolute change in a drive motor's encoder reading divided by chassis degrees turned in place |
| `LIFT_MOTOR_DEGREES_PER_INCH` | Absolute change in the port 5 motor's encoder reading divided by the vertical rise at the claw. Measure over the intended height range |
| `CLAW_OPEN_STATE` | `True` if L1 opens the claw in the driver program, or `False` if L2 opens it |
| `OUTRIGGER_EXTEND_STATE` | Use the polarity that works in iteration 1-2. The imported value is `True` |

## Test modes

- Set `PROGRAM_MODE = "timed"` to run the original opening. It drives at 50% speed, deploys the outriggers at 300 ms, and brakes at 500 ms.
- Set `PROGRAM_MODE = "outrigger"` for a stationary test. Controller A sets port B HIGH and Controller B sets it LOW.

## Changelog

- Fixed a V5 Brain runtime error in the teach menu and removed the same unsupported call from replay.
- Added controller-driven teaching, encoder smoothing and replay, a 30-second arming countdown, and saved measurement browsing with a scaled Override field map.

- Imported iteration 1-2 as a standalone program, including the original timed opening and stationary port B test.
- Added the encoder-based scoring route, DR4B position hold, claw release, and Brain status messages.
