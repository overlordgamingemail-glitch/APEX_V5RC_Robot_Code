# APEX V5RC Autonomous Iteration 2

This competition program places the preloaded cup and pin. It uses the same V5 motor ports and reversal settings as iteration 1. Driver control is a placeholder.

## Match sequence

1. Display **AUTONOMOUS** on the Brain, close the claw, and start driving forward for **X inches**.
2. Command the outriggers to extend on three-wire port B about **0.3 seconds after the forward drive starts**. If the first move finishes early, the robot waits for the deployment command before turning. The outriggers stay extended for the rest of the routine.
3. Turn in place toward the configured side, then drive forward in that direction for **Y inches**. The default turn is 90 degrees. The second distance is measured after the turn.
4. Raise the DR4B by **Z vertical inches** from its starting height and hold it there. Open the claw on three-wire port A to release the cup and pin. The claw flip motor stays idle.

The program checks each motor's encoder at every stage. If a move times out, the motors from that stage stop, the Brain names the failed step, and the routine ends with the claw closed. Missing settings produce a message before any autonomous movement starts.

## Fill in the settings

Edit the constants at the top of [src/main.py](src/main.py). Use positive numbers for the distances and calibration values.

| Setting                               | What to enter                                                                                         |
| ------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `FORWARD_INCHES`                      | X, the first forward distance from the starting position                                              |
| `SIDE_INCHES`                         | Y, the distance to drive after turning                                                                |
| `TURN_SIDE`                           | `"left"` or `"right"`, from the robot's point of view                                                 |
| `TURN_DEGREES`                        | Turn angle in degrees. Starts at 90                                                                   |
| `LIFT_INCHES`                         | Z, the vertical height the claw needs to rise                                                         |
| `DRIVE_MOTOR_DEGREES_PER_INCH`        | Drive motor encoder degrees traveled divided by measured forward inches                               |
| `TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE` | Absolute drive motor encoder degrees during an in-place turn divided by the measured robot turn angle |
| `LIFT_MOTOR_DEGREES_PER_INCH`         | Lift motor encoder degrees traveled divided by measured vertical rise at the claw                     |
| `CLAW_OPEN_STATE`                     | `True` if L1 opens the claw in your driver program, or `False` if L2 opens it                         |

Measure calibration values on the robot using the intended lift starting height and a surface similar to the field. The DR4B linkage can change how far the claw rises per motor degree, so calibrate over the same height range you plan to use. Wheel slip can also change the actual distance and turn angle, so verify the full path with the preload before using it in a match. Adjust the movement speeds and per-move timeout in the same settings block as needed.

## Changelog

- Upgraded the autonomous Brain screen with a red double frame below the runtime header, a red-and-orange pulsing APEX title, and centered V5RC and AUTONOMOUS labels. The status line shows the current step, confirms when the claw opens, or identifies a missing setting or timed-out movement. The pulse runs while the movements are in progress, and the final status stays on screen until driver control begins.
