# APEX V5RC · Override quadrant preload autonomous

Four standalone field-control programs. Each starts from a perimeter wall, scores one pin on the alliance goal in its quadrant, and backs away. They use no microSD card, taught run, calibration command, or confirmation countdown.

## Where to put the robot

Use **Audience View** in the official field drawing. Stand at the bottom of that drawing. North is the far wall. West is the red alliance station wall. East is the blue alliance station wall. In every case the **back of the robot touches the inside face of the wall**, and the front points squarely into the field. Align the **pin's release centerline** with the center of the listed goal. The tape measure marks give you the starting sightline. Use the physical goal to finalize alignment. [Official quadrant labels, Figure Q-1](https://manuals.vex.com/v5/override/v2.1/definitions/) · [Field element locations, Appendix A](https://manuals.vex.com/pdf/vex-v5-override-game-manual-v2.1.pdf?v=13d65ed2#page=137)

| Program | Quadrant | Back against | Sightline along that wall | Front points | Goal center in Audience View (X, Y), inches |
| --- | --- | --- | --- | --- | --- |
| `src/mainR1.py` | Red 1 | West wall | 46.66 in north from the southwest corner | East | (23.11, 46.66) |
| `src/mainR2.py` | Red 2 | South wall | 46.66 in east from the southwest corner | North | (46.66, 23.11) |
| `src/mainB1.py` | Blue 1 | East wall | 46.66 in south from the northeast corner | West | (117.30, 93.75) |
| `src/mainB2.py` | Blue 2 | North wall | 46.66 in west from the northeast corner | South | (93.75, 117.30) |

1. Coordinate the quadrant with your alliance partner. With the lift down and outriggers retracted, place the robot as above, on the tiles, with the rear touching the perimeter. The chassis, claw and pin must clear the goal, loader, toggle, load zone and other objects at the start. Check that the straight lane and outrigger sweep are clear.
2. With field control disabled, launch the matching program and check that the Brain shows the correct quadrant and wall. The program closes the claw to the configured state. Use **one alliance-colored pin**, held upright in the orientation your claw can drop into the goal. Set the flip by hand to the scoring orientation before powering or starting the robot. The autonomous leaves the flip at that angle. Current SG1 and SG5 allow one pin as a preload, so the routine uses a pin alone. [Override starting and preload rules](https://manuals.vex.com/v5/override/v2.1/game/)
3. Field control starts autonomous. The robot moves off the wall, extends the outriggers after roughly 0.3 seconds of measured forward travel, raises the DR4B, drives the remaining distance, opens the claw and backs away. Standard arcade, DR4B, claw and flip controls take over when the driver period starts.

## Check these once on your robot

All four files use the same values. Check the values before your enabled run. These starting values come from assumptions about the robot, so update the same values in all four files if yours differ.

| Setting | Starting value and what to measure |
| --- | --- |
| `WHEEL_DIAMETER_IN` and `MOTOR_TURNS_PER_WHEEL_TURN` | 3.25 in and 1.0. Use the actual wheel diameter and external reduction. A 36-tooth motor gear driving a 60-tooth wheel gear means 60 ÷ 36 = 1.667. The 6:1 smart-motor cartridge is already accounted for by the output encoder. |
| `REAR_TO_PIN_IN` | 17.0 in. Measure horizontally from the rearmost part that touches the wall to the center of the pin at the upper scoring position. Use the pin's centerline, not the face of the claw. |
| `GOAL_WALL_IN` | 23.11 in from the field drawing. Use the distance from the inside face of the actual wall to the goal center if it differs. The commanded drive distance is this value minus `REAR_TO_PIN_IN` (6.11 in with the starting values). |
| `CLAW_OPEN_STATE` | `False` assumes **L2 opens**. Set it to `True` across all four files if **L1 opens**. |
| `LIFT_MIN_DEG`, `LIFT_MAX_DEG` | 90 to 720 motor degrees of upward travel. Check that your intended upper stop is within this range, the pin clears the rim at that height, and the linkage can move there without a collision. Confirm legal extension and keep hands clear of the linkage. |

With the drive disabled, dry-fit the chassis and preload at the proposed release pose. Check that the pin is centered over the opening and can drop into that goal, that the robot and raised lift clear the field pieces, and that the outriggers have room to deploy. Keep the robot square to the wall for the enabled run. On the Brain, **STOPPED** reports why the run stopped. A lift or drive fault before release keeps the pin clamped. A full lift stroke alone can't verify that the pin is over the opening.

### How the DR4B detects the top

Both lift motors raise at 30% commanded velocity. The code measures their torque during the lift. It stops and holds when **both** motors slow below 5% velocity and each reports a sustained torque increase of at least 0.20 Nm for 100 ms after the minimum travel. Early obstruction, uneven travel, no motion, failure to detect the load rise, and exceeding the time or travel limit all stop autonomous. A load increase can also indicate a bind, which is why the physical lift stroke and clearances need checking. [VEX motor torque and velocity readings](https://api.vex.com/v5/home/python/Motion/motor_and_motor_group.html)

## Download the four programs

The project's `.vscode/vex_project_settings.json` selects the file in `project.python.main` and the Brain slot in `project.slot`. The project starts with **R1 in slot 2**. To keep all four versions available, change these two entries and download once per row. Each file is a complete program. The Brain's program name may be the same in each slot, so use the slot number and the quadrant shown on its opening screen.

| Slot | Entry point |
| --- | --- |
| 2 | `src/mainR1.py` |
| 3 | `src/mainR2.py` |
| 4 | `src/mainB1.py` |
| 5 | `src/mainB2.py` |

## Changelog

- Replaced SD replay with four standalone, field-controlled preload routes using the official quadrants.
- Added encoder-controlled drive and a two-motor torque and velocity check for the DR4B.
- Added wall placement instructions, Brain quadrant identification, and per-slot download instructions.
