# APEX V5RC Autonomous 1-1

The first autonomous routine drives the robot forward at 50% of maximum motor speed for half a second, then brakes. The program is in [src/main.py](src/main.py).

## What happens at startup

The program imports the VEX Python library, creates the V5 Brain and primary Controller objects, and sets up the motors and pneumatic outputs. It sets the claw flip motor's velocity to 100% for future commands, which does not move the motor by itself. Both pneumatic outputs start at `False`.

| Port | Device | Gear ratio | Motor reversed in code |
| --- | --- | --- | --- |
| Smart Port 1 | Left drive motor `driveL1` | 6:1 | Yes |
| Smart Port 2 | Left drive motor `driveL2` | 6:1 | Yes |
| Smart Port 3 | Right drive motor `driveR1` | 6:1 | No |
| Smart Port 4 | Right drive motor `driveR2` | 6:1 | No |
| Smart Port 5 | Lift motor `dr4b` | 18:1 | No |
| Smart Port 6 | Lift motor `dr4b2` | 18:1 | Yes |
| Smart Port 7 | Claw flip motor `claw_flip` | 18:1 | No |
| Three-wire A | Claw piston output `claw_piston` | | |
| Three-wire B | Outrigger piston output `outrgr_pistons` | | |

The program registers `autonomous()` and `user_control()` with the VEX `Competition` object and clears the Brain screen. The forward movement begins when competition control starts the autonomous phase.

## What happens during autonomous

1. `autonomous()` clears the Brain screen to black and displays **AUTONOMOUS** in red using the `PROP40` font at `(105, 135)`.
2. It commands all four drivetrain motors to spin forward at 50% velocity. The motor reversal settings account for the opposite mounting directions on the two sides.
3. After 0.3 seconds of driving, it sets the outrigger output on three-wire port B to `True` to extend the outriggers. The output stays on after the drive stops.
4. It keeps driving for another 0.2 seconds, for a total of 0.5 seconds.
5. It calls `stop_drive()`, which stops all four drive motors in `BRAKE` mode. The movement runs once per autonomous start. The lift, claw flip, and claw piston receive no commands during this phase.

The routine controls how long the motors run. The actual distance traveled depends on the robot and the driving surface.

## What happens during driver control

When competition control starts the driver phase, `user_control()` clears the screen and prints `driver control`. This function is a placeholder that waits in a loop every 20 milliseconds. It does not read the controller or move any mechanisms.
