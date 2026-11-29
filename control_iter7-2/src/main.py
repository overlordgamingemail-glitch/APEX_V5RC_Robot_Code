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

brain.screen.set_pen_color(Color.RED)
apex_center_y = title_top + line_height + line_gap + line_height // 2
apex_max_width = apex_width
apex_max_height = line_height
brain.screen.print_at("APEX", x=(480 - apex_width) // 2, y=apex_center_y - line_height // 2)
apex_is_large = True
apex_pulse_interval = 300
next_apex_pulse = brain.timer.time(MSEC) + apex_pulse_interval

brain.screen.set_pen_color(Color.WHITE)
brain.screen.print_at("V5RC", x=(480 - v5rc_width) // 2, y=title_top + (line_height * 2) + line_gap)

claw_flip_target = 0
claw_flip_button_was_pressed = False
claw_flip.spin_to_position(0, DEGREES, True)

while True:
    if brain.timer.time(MSEC) >= next_apex_pulse:
        apex_is_large = not apex_is_large
        if apex_is_large:
            brain.screen.set_font(FontType.PROP60)
        else:
            brain.screen.set_font(FontType.PROP40)
        apex_width = brain.screen.get_string_width("APEX")
        apex_height = brain.screen.get_string_height("APEX")
        brain.screen.set_fill_color(Color.BLACK)
        brain.screen.fill_rectangle(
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
    turn    = controller.axis1.position()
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

    # Arcade math
    left_speed  = forward + turn
    right_speed = forward - turn
    max_speed = max(abs(left_speed), abs(right_speed))
    if max_speed > 100:
        left_speed = left_speed * 100 / max_speed
        right_speed = right_speed * 100 / max_speed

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
    

#W APEX V5RC 🗣️