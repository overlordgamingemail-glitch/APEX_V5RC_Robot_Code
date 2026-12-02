# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       lapto                                                        #
# 	Created:      11/30/2026, 4:34:00 PM                                       #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
from vex import *

# Fill in these values before running autonomous on the robot.
FORWARD_INCHES = None
SIDE_INCHES = None
TURN_SIDE = None  # "left" or "right"
TURN_DEGREES = 90
LIFT_INCHES = None

DRIVE_MOTOR_DEGREES_PER_INCH = None
TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE = None
LIFT_MOTOR_DEGREES_PER_INCH = Nones
CLAW_OPEN_STATE = None  # True if L1 opens the claw, False if L2 opens it.

DRIVE_SPEED_PERCENT = 50
TURN_SPEED_PERCENT = 30
LIFT_SPEED_PERCENT = 25
OUTRIGGER_DELAY_MS = 300
MOTION_TIMEOUT_MS = 3000  # Per movement; tune after measuring the route.
POSITION_TOLERANCE_DEGREES = 5
APEX_PULSE_INTERVAL_MS = 300

brain = Brain()
controller = Controller(PRIMARY)

driveL1 = Motor(Ports.PORT1, GearSetting.RATIO_6_1, True)
driveL2 = Motor(Ports.PORT2, GearSetting.RATIO_6_1, True)
driveR1 = Motor(Ports.PORT3, GearSetting.RATIO_6_1, False)
driveR2 = Motor(Ports.PORT4, GearSetting.RATIO_6_1, False)

dr4b = Motor(Ports.PORT5, GearSetting.RATIO_18_1, False)
dr4b2 = Motor(Ports.PORT6, GearSetting.RATIO_18_1, True)
claw_flip = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)

claw_piston = DigitalOut(brain.three_wire_port.a)
outrgr_pistons = DigitalOut(brain.three_wire_port.b)
outrgr_pistons.set(False)
if CLAW_OPEN_STATE in (True, False):
    claw_piston.set(not CLAW_OPEN_STATE)

left_drive = (driveL1, driveL2)
right_drive = (driveR1, driveR2)
drive_motors = left_drive + right_drive
lift_motors = (dr4b, dr4b2)


apex_pulse_phase = None


def print_centered(text, font, color, y, opaque=False):
    screen = brain.screen
    screen.set_font(font)
    screen.set_pen_color(color)
    x = (480 - screen.get_string_width(text)) // 2
    screen.print_at(text, x=x, y=y, opaque=opaque)


def update_apex_pulse(now):
    global apex_pulse_phase
    phase = (now // APEX_PULSE_INTERVAL_MS) % 2
    if phase != apex_pulse_phase:
        color = Color.RED if phase == 0 else Color.ORANGE
        print_centered("APEX", FontType.PROP40, color, 94, opaque=True)
        apex_pulse_phase = phase


def show_auto_status(message, color=Color.WHITE):
    screen = brain.screen
    screen.set_pen_color(Color.BLACK)
    screen.set_fill_color(Color.BLACK)
    screen.draw_rectangle(24, 177, 432, 41)
    print_centered(message, FontType.PROP20, color, 204)


def draw_auto_screen():
    global apex_pulse_phase
    screen = brain.screen
    screen.clear_screen(Color.BLACK)
    screen.set_fill_color(Color.BLACK)
    screen.set_pen_color(Color.RED)
    screen.draw_rectangle(14, 36, 452, 192)
    screen.draw_rectangle(21, 43, 438, 178)
    apex_pulse_phase = None
    update_apex_pulse(brain.timer.time(MSEC))
    print_centered("V5RC", FontType.PROP20, Color.WHITE, 119)
    print_centered("AUTONOMOUS", FontType.PROP40, Color.RED, 164)


def move_motors(moves, speed, stop_mode, deploy_outriggers=False):
    """Run relative encoder moves together and check every motor's target."""
    targets = []
    started = brain.timer.time(MSEC)
    for motor, degrees in moves:
        targets.append((motor, motor.position(DEGREES) + degrees))
        motor.set_stopping(stop_mode)
        direction = FORWARD if degrees > 0 else REVERSE
        motor.spin_for(direction, abs(degrees), DEGREES, speed, PERCENT, False)

    deployed = False
    while True:
        now = brain.timer.time(MSEC)
        elapsed = now - started
        if deploy_outriggers and not deployed and elapsed >= OUTRIGGER_DELAY_MS:
            outrgr_pistons.set(True)
            deployed = True

        reached_target = all(
            abs(motor.position(DEGREES) - target) <= POSITION_TOLERANCE_DEGREES
            for motor, target in targets
        )
        ready = reached_target and (not deploy_outriggers or deployed)
        if ready or elapsed >= MOTION_TIMEOUT_MS:
            for motor, target in targets:
                motor.stop(stop_mode)
            return ready
        update_apex_pulse(now)
        wait(10, MSEC)


def autonomous():
    draw_auto_screen()

    settings = (
        FORWARD_INCHES, SIDE_INCHES, TURN_DEGREES, LIFT_INCHES,
        DRIVE_MOTOR_DEGREES_PER_INCH, TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE,
        LIFT_MOTOR_DEGREES_PER_INCH,
    )
    if (any(value is None or value <= 0 for value in settings)
            or TURN_SIDE not in ("left", "right")
            or CLAW_OPEN_STATE not in (True, False)):
        show_auto_status("Fill in autonomous settings", Color.ORANGE)
        return

    claw_piston.set(not CLAW_OPEN_STATE)
    outrgr_pistons.set(False)

    show_auto_status("Driving forward")
    forward_degrees = FORWARD_INCHES * DRIVE_MOTOR_DEGREES_PER_INCH
    forward_moves = [(motor, forward_degrees) for motor in drive_motors]
    if not move_motors(forward_moves, DRIVE_SPEED_PERCENT, BRAKE, True):
        show_auto_status("Forward move timed out", Color.ORANGE)
        return

    show_auto_status("Turning " + TURN_SIDE)
    turn_degrees = TURN_DEGREES * TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE
    left_degrees = turn_degrees if TURN_SIDE == "right" else -turn_degrees
    turn_moves = [(motor, left_degrees) for motor in left_drive]
    turn_moves += [(motor, -left_degrees) for motor in right_drive]
    if not move_motors(turn_moves, TURN_SPEED_PERCENT, BRAKE):
        show_auto_status("Turn timed out", Color.ORANGE)
        return

    show_auto_status("Driving to placement")
    side_degrees = SIDE_INCHES * DRIVE_MOTOR_DEGREES_PER_INCH
    side_moves = [(motor, side_degrees) for motor in drive_motors]
    if not move_motors(side_moves, DRIVE_SPEED_PERCENT, BRAKE):
        show_auto_status("Side move timed out", Color.ORANGE)
        return

    show_auto_status("Raising DR4B")
    lift_degrees = LIFT_INCHES * LIFT_MOTOR_DEGREES_PER_INCH
    lift_moves = [(motor, lift_degrees) for motor in lift_motors]
    if not move_motors(lift_moves, LIFT_SPEED_PERCENT, HOLD):
        show_auto_status("Lift timed out", Color.ORANGE)
        return

    claw_piston.set(CLAW_OPEN_STATE)
    show_auto_status("Cup and pin released", Color.GREEN)


def user_control():
    brain.screen.clear_screen()
    brain.screen.set_pen_color(Color.WHITE)
    brain.screen.set_font(FontType.PROP20)
    brain.screen.print("driver control")
    while True:
        wait(20, MSEC)


comp = Competition(user_control, autonomous)
brain.screen.clear_screen()
