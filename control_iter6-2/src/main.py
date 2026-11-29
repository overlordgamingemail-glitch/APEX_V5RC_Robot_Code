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

brain.screen.clear_screen()
if not brain.sdcard.is_inserted():
    brain.screen.print("Insert SD card")
elif not brain.sdcard.exists("drive_apex.bmp"):
    brain.screen.print("drive_apex.bmp missing")
else:
    brain.screen.draw_image_from_file("drive_apex.bmp", 200, 99)

claw_flip_target = 0
claw_flip_button_was_pressed = False
claw_flip.spin_to_position(0, DEGREES, True)

while True:
    # Joystick
    forward = controller.axis3.position()
    turn    = controller.axis1.position()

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
        dr4b.spin(FORWARD, 100, PERCENT)
        dr4b2.spin(FORWARD, 100, PERCENT)
    elif controller.buttonR2.pressing():
        dr4b.spin(REVERSE, 100, PERCENT)
        dr4b2.spin(REVERSE, 100, PERCENT)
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