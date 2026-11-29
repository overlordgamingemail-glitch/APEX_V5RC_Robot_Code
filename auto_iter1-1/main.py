# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       lapto                                                        #
# 	Created:      11/29/2026, 6:23:56 PM                                       #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
from vex import *

brain = Brain()
controller = Controller(PRIMARY)

# Drive motors
driveL1 = Motor(Ports.PORT1, GearSetting.RATIO_6_1, True)
driveL2 = Motor(Ports.PORT2, GearSetting.RATIO_6_1, True)
driveR1 = Motor(Ports.PORT3, GearSetting.RATIO_6_1, False)
driveR2 = Motor(Ports.PORT4, GearSetting.RATIO_6_1, False)

# Mechanism motors
dr4b = Motor(Ports.PORT5, GearSetting.RATIO_18_1, False)
dr4b2 = Motor(Ports.PORT6, GearSetting.RATIO_18_1, True)
claw_flip = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)
claw_flip.set_velocity(100, PERCENT)

# Pneumatics
claw_piston = DigitalOut(brain.three_wire_port.a)
outrgr_pistons = DigitalOut(brain.three_wire_port.b)
claw_piston.set(False)
outrgr_pistons.set(False)


def stop_drive():
    """Stop all four drivetrain motors."""
    driveL1.stop(BRAKE)
    driveL2.stop(BRAKE)
    driveR1.stop(BRAKE)
    driveR2.stop(BRAKE)


def autonomous():
    brain.screen.clear_screen(Color.BLACK)
    brain.screen.set_pen_color(Color.RED)
    brain.screen.set_font(FontType.PROP40)
    brain.screen.print_at("AUTONOMOUS", x=105, y=135)

    # Drive forward at 50% power for 0.5 seconds.
    driveL1.spin(FORWARD, 50, PERCENT)
    driveL2.spin(FORWARD, 50, PERCENT)
    driveR1.spin(FORWARD, 50, PERCENT)
    driveR2.spin(FORWARD, 50, PERCENT)

    wait(300, MSEC)
    outrgr_pistons.set(True)
    wait(200, MSEC)
    stop_drive()


def user_control():
    brain.screen.clear_screen()
    brain.screen.print("driver control")
    # Driver-control code can be added here later.
    while True:
        wait(20, MSEC)


# create competition instance
comp = Competition(user_control, autonomous)

# actions to do when the program starts
brain.screen.clear_screen()
