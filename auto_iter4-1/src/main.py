from vex import *

brain = Brain()
controller = Controller(PRIMARY)

driveL1 = Motor(Ports.PORT1, GearSetting.RATIO_6_1, True)
driveL2 = Motor(Ports.PORT2, GearSetting.RATIO_6_1, True)

driveR1 = Motor(Ports.PORT3, GearSetting.RATIO_6_1, False)
driveR2 = Motor(Ports.PORT4, GearSetting.RATIO_6_1, False)

dr4b = Motor(Ports.PORT5, GearSetting.RATIO_18_1, False)
dr4b2 = Motor(Ports.PORT6, GearSetting.RATIO_18_1, True)
claw_flip = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)
claw_flip.set_velocity(100, PERCENT)

claw_piston = DigitalOut(brain.three_wire_port.a)
claw_piston.set(False)
outrgr_pistons = DigitalOut(brain.three_wire_port.b)
outrgr_pistons.set(False)
outrgr_extended = False

# Adjust wheel diameter / gear ratio if needed for exact 6-inch travel
WHEEL_DIAMETER_IN = 3.25
DRIVE_GEAR_RATIO = 1.0
PI = 3.14159265

claw_flip_target = 0


def draw_apex_banner():
    brain.screen.clear_screen(Color.BLACK)

    # Keep the frame and title below the Brain's runtime header.
    brain.screen.set_pen_color(Color.RED)
    brain.screen.draw_rectangle(14, 36, 452, 192)
    brain.screen.draw_rectangle(22, 44, 436, 176)
    brain.screen.draw_rectangle(22, 44, 436, 8)
    brain.screen.draw_rectangle(22, 212, 436, 8)

    brain.screen.set_font(FontType.PROP60)
    apex_width = brain.screen.get_string_width("APEX")
    v5rc_width = brain.screen.get_string_width("V5RC")
    line_height = brain.screen.get_string_height("APEX")
    line_gap = 16
    title_top = 36 + (192 - (line_height * 2 + line_gap)) // 2
    apex_center_y = title_top + line_height + line_gap + line_height // 2

    brain.screen.set_pen_color(Color.RED)
    brain.screen.print_at("APEX", x=(480 - apex_width) // 2, y=apex_center_y - line_height // 2)

    brain.screen.set_pen_color(Color.WHITE)
    brain.screen.print_at("V5RC", x=(480 - v5rc_width) // 2, y=title_top + (line_height * 2) + line_gap)

    return apex_width, line_height, apex_center_y


def drive_forward_inches(inches, speed=40, timeout_ms=1500):
    for m in (driveL1, driveL2, driveR1, driveR2):
        m.reset_position()

    target_deg = (inches / (PI * WHEEL_DIAMETER_IN)) * DRIVE_GEAR_RATIO * 360.0
    elapsed = 0

    for m in (driveL1, driveL2, driveR1, driveR2):
        m.spin(FORWARD, speed, PERCENT)

    while elapsed < timeout_ms:
        avg_deg = (
            driveL1.position(DEGREES)
            + driveL2.position(DEGREES)
            + driveR1.position(DEGREES)
            + driveR2.position(DEGREES)
        ) * 0.25
        if avg_deg >= target_deg:
            break
        wait(20, MSEC)
        elapsed += 20

    for m in (driveL1, driveL2, driveR1, driveR2):
        m.stop(BRAKE)


def pre_autonomous():
    claw_flip.spin_to_position(0, DEGREES, True)
    draw_apex_banner()


def autonomous():
    global outrgr_extended
    if not outrgr_extended:
        outrgr_pistons.set(True)
        outrgr_extended = True

    drive_forward_inches(6.0, speed=40, timeout_ms=1500)


def user_control():
    global outrgr_extended, claw_flip_target
    apex_max_width, apex_max_height, apex_center_y = draw_apex_banner()
    apex_is_large = True
    apex_pulse_interval = 300
    next_apex_pulse = brain.timer.time(MSEC) + apex_pulse_interval
    claw_flip_button_was_pressed = False

    while True:
        if brain.timer.time(MSEC) >= next_apex_pulse:
            apex_is_large = not apex_is_large
            if apex_is_large:
                brain.screen.set_font(FontType.PROP60)
            else:
                brain.screen.set_font(FontType.PROP40)
            apex_width = brain.screen.get_string_width("APEX")
            apex_height = brain.screen.get_string_height("APEX")
            brain.screen.set_pen_color(Color.BLACK)
            brain.screen.set_fill_color(Color.BLACK)
            brain.screen.draw_rectangle(
                (480 - apex_max_width) // 2 - 2,
                apex_center_y - apex_max_height // 2 - 2,
                apex_max_width + 4,
                apex_max_height + 4,
            )
            if apex_is_large:
                brain.screen.set_pen_color(Color.RED)
            else:
                brain.screen.set_pen_color(Color.ORANGE)
            brain.screen.print_at(
                "APEX",
                x=(480 - apex_width) // 2,
                y=apex_center_y - apex_height // 2,
            )
            brain.screen.set_font(FontType.PROP60)
            next_apex_pulse = brain.timer.time(MSEC) + apex_pulse_interval

        # Joystick
        forward = controller.axis3.position()
        turn = controller.axis1.position()
        axis2 = controller.axis2.position()
        axis4 = controller.axis4.position()

        if not outrgr_extended and (
            abs(forward) >= 5 or abs(turn) >= 5
            or abs(axis2) >= 5 or abs(axis4) >= 5
        ):
            outrgr_pistons.set(True)
            outrgr_extended = True

        # Deadband
        if abs(forward) < 5:
            forward = 0
        if abs(turn) < 5:
            turn = 0

        # Arcade math: turn in place with both sides in opposite directions like a tank
        if turn != 0:
            left_speed = turn
            right_speed = -turn
        else:
            left_speed = forward
            right_speed = forward

        # Motor output
        driveL1.spin(FORWARD, left_speed, PERCENT)
        driveL2.spin(FORWARD, left_speed, PERCENT)
        driveR1.spin(FORWARD, right_speed, PERCENT)
        driveR2.spin(FORWARD, right_speed, PERCENT)

        # Claw piston controls
        if controller.buttonL1.pressing():
            claw_piston.set(True)
        elif controller.buttonL2.pressing():
            claw_piston.set(False)

        if controller.buttonR1.pressing():
            dr4b.spin(FORWARD, 70, PERCENT)
            dr4b2.spin(FORWARD, 70, PERCENT)
        elif controller.buttonR2.pressing():
            dr4b.spin(REVERSE, 70, PERCENT)
            dr4b2.spin(REVERSE, 70, PERCENT)
        else:
            dr4b.stop()
            dr4b2.stop()

        claw_flip_button_pressed = controller.buttonX.pressing()
        if claw_flip_button_pressed and not claw_flip_button_was_pressed:
            if claw_flip_target == 0:
                claw_flip_target = 180
            else:
                claw_flip_target = 0
            claw_flip.spin_to_position(claw_flip_target, DEGREES, False)
        claw_flip_button_was_pressed = claw_flip_button_pressed

        wait(20, MSEC)


comp = Competition(user_control, autonomous)
pre_autonomous()
