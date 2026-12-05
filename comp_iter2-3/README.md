# APEX V5RC · comp_iter2-3

One competition program combines the team's **7-3-2 driver controls** with the **5-5 preload autonomous**. VEX field control starts each phase. The project downloads `src/main.py` to Brain slot **1**.

## Match setup

1. Put the DR4B fully down before starting the program. Load and secure the preload pin in the claw. The default wiring assumes **L2 opens the claw** and **L1 closes it**.
2. Start the program with field control disabled. Keep the robot still while the inertial sensor on **Smart Port 8** calibrates. Wait for **MATCH READY**.
3. Use the starting position and heading you verified in practice. The program follows a single route and assumes there is a clear **23-inch** path ahead, room to deploy the outriggers after **6 inches**, and a goal ahead after a **90° left turn**.
4. Let field control start autonomous. Watch the Brain for the active step or an **AUTO STOPPED** message.

## What autonomous does

| Step | Robot behavior |
| --- | --- |
| Leave the wall | Clamps the pin and holds the lift down. Drives **6 inches**, extends the outriggers, and waits **260 ms**. |
| Line up with the goal | Continues to **23 inches total** from the start, then turns **90° left** using the Port 8 IMU. |
| Confirm contact | Creeps forward at **10% commanded speed**. The program looks for an IMU acceleration spike followed by a drop in drive-motor speed. If contact is unconfirmed within **30 inches** or **3.2 seconds**, it stops with the claw closed. |
| Score | With the chassis stopped, sends both DR4B motors a downward command in the **R2 direction**. Applies pressure for **120 ms**, opens the claw, keeps pressing for **300 ms**, then stops the lift in **HOLD**. The scoring command uses **20% speed** and a **25% torque limit**. |

The program uses the lift's startup position to check that it is down. If either motor moves more than **12 encoder degrees** away from that position before release, autonomous stops with the pin clamped. The R2-style command applies downward pressure during scoring while the startup position serves as a check.

## Driver controls

| Input | Action |
| --- | --- |
| Axis 3 | Drive forward or backward. |
| Axis 1 | Turn in place. Turning takes priority when both drive axes are active. |
| R1 / R2 | Raise / lower the DR4B. Releasing both holds the lift. |
| L1 / L2 | Close / open the claw with the configured valve orientation. |
| X | Toggle the claw flip by 180 motor degrees. |
| First joystick movement | Deploys the outriggers if they are still retracted. |

## Field checks and troubleshooting

- Check that **3.25-inch wheels** and **1:1 external gearing** match the robot. The distance calculations use those values.
- Check that the outriggers clear the wall at 6 inches, the goal is centered after the left turn, and the downward scoring pressure keeps the pin secure.
- **P8 IMU not ready** means the inertial sensor is disconnected or calibration did not finish. Check the cable and restart with the robot still.
- **No confirmed goal contact** or **Bump without wheel slowdown** means the program kept the claw closed. Check the approach and goal alignment before changing the impact threshold.
- **DR4B moved from down** means an encoder moved outside the scoring tolerance. Check that the lift starts fully down and the linkage can press down without binding.

The combined program passed the installed VEX SDK check and offline scenarios for goal contact, missed contact, field disable, driver control, and downward pressure through release. The starting position, outrigger clearance, contact sensing, and pin placement need a physical field test.

## Changelog

- Combined the 5-5 wall departure, left turn, and contact-gated scoring routine with the 7-3-2 team drive controls.
- Added a brief, torque-limited downward DR4B command before and through claw release.
