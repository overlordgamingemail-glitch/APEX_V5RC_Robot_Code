# ---------------------------------------------------------------------------- #
#                                                                              #
# 	Module:       main.py                                                      #
# 	Author:       lapto                                                        #
# 	Created:      12/2/2026, 6:37:28 PM                                        #
# 	Description:  V5 project                                                   #
#                                                                              #
# ---------------------------------------------------------------------------- #

# Library imports
from vex import *
from math import cos, sin, pi

# Choose "teach", "preset", "timed", or "outrigger".
PROGRAM_MODE = "teach"
OUTRIGGER_EXTEND_STATE = True  # Match the setting that worked in iteration 1-2.

# Fill in these values for the scoring route.
FORWARD_INCHES = None
SIDE_INCHES = None
TURN_SIDE = None  # "left" or "right"
TURN_DEGREES = 90
LIFT_INCHES = None

DRIVE_MOTOR_DEGREES_PER_INCH = None
TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE = None
LIFT_MOTOR_DEGREES_PER_INCH = None
CLAW_OPEN_STATE = None  # True if L1 opens the claw, False if L2 opens it.

DRIVE_SPEED_PERCENT = 50
TURN_SPEED_PERCENT = 30
LIFT_SPEED_PERCENT = 25
OUTRIGGER_DELAY_MS = 300
MOTION_TIMEOUT_MS = 3000  # Per movement; tune after measuring the route.
POSITION_TOLERANCE_DEGREES = 5
APEX_PULSE_INTERVAL_MS = 300

# Optional map origin in inches and clockwise degrees. See README.
OVERRIDE_START_POSE = None  # (x, y, heading) from the Appendix A audience view.
OVERRIDE_FIELD_INCHES = 140.41
OVERRIDE_GOALS = (
    (46.66, 23.11, "red"), (23.11, 46.66, "red"),
    (93.75, 117.30, "blue"), (117.30, 93.75, "blue"),
    (93.75, 23.11, "neutral"), (117.30, 46.66, "neutral"),
    (23.11, 93.75, "neutral"), (46.66, 117.30, "neutral"),
    (70.20, 70.20, "neutral"),
)

ROUTE_FILE = "OVR31.CSV"
ROUTE_HEADER = "ms,left1,left2,right1,right2,lift1,lift2,flip,claw,outriggers"
SAMPLE_MS = 50
MAX_TEACH_MS = 30000
MAX_ROUTE_ROWS = MAX_TEACH_MS // SAMPLE_MS + 10
RESET_MS = 30000
TRACK_MOTORS_LIMITS_RPM = (360, 360, 360, 360, 120, 120, 100)
TRACK_TOLERANCES = (14, 14, 14, 14, 8, 8, 10)
TRACK_ERROR_LIMITS = (300, 300, 300, 300, 90, 90, 90)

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
outrgr_pistons.set(not OUTRIGGER_EXTEND_STATE)


left_drive = (driveL1, driveL2)
right_drive = (driveR1, driveR2)
drive_motors = left_drive + right_drive
lift_motors = (dr4b, dr4b2)
recorded_motors = drive_motors + lift_motors + (claw_flip,)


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
            outrgr_pistons.set(OUTRIGGER_EXTEND_STATE)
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


def run_scoring():
    draw_auto_screen()

    positive_settings = (
        ("forward inches", FORWARD_INCHES),
        ("side inches", SIDE_INCHES),
        ("turn degrees", TURN_DEGREES),
        ("lift inches", LIFT_INCHES),
        ("drive degrees per inch", DRIVE_MOTOR_DEGREES_PER_INCH),
        ("turn calibration", TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE),
        ("lift degrees per inch", LIFT_MOTOR_DEGREES_PER_INCH),
    )
    measurements = []
    for label, value in positive_settings:
        if value is None or value <= 0:
            show_auto_status("Set " + label, Color.ORANGE)
            return
        measurements.append(float(value))
    if TURN_SIDE not in ("left", "right"):
        show_auto_status("Set turn side", Color.ORANGE)
        return
    if CLAW_OPEN_STATE not in (True, False):
        show_auto_status("Set claw open state", Color.ORANGE)
        return

    claw_piston.set(not CLAW_OPEN_STATE)
    outrgr_pistons.set(not OUTRIGGER_EXTEND_STATE)

    forward_inches, side_inches, turn_angle, lift_inches, drive_scale, turn_scale, lift_scale = measurements

    show_auto_status("Driving forward")
    forward_degrees = forward_inches * drive_scale
    forward_moves = [(motor, forward_degrees) for motor in drive_motors]
    if not move_motors(forward_moves, DRIVE_SPEED_PERCENT, BRAKE, True):
        show_auto_status("Forward move timed out", Color.ORANGE)
        return

    show_auto_status("Turning " + TURN_SIDE)
    turn_degrees = turn_angle * turn_scale
    left_degrees = turn_degrees if TURN_SIDE == "right" else -turn_degrees
    turn_moves = [(motor, left_degrees) for motor in left_drive]
    turn_moves += [(motor, -left_degrees) for motor in right_drive]
    if not move_motors(turn_moves, TURN_SPEED_PERCENT, BRAKE):
        show_auto_status("Turn timed out", Color.ORANGE)
        return

    show_auto_status("Driving to placement")
    side_degrees = side_inches * drive_scale
    side_moves = [(motor, side_degrees) for motor in drive_motors]
    if not move_motors(side_moves, DRIVE_SPEED_PERCENT, BRAKE):
        show_auto_status("Side move timed out", Color.ORANGE)
        return

    show_auto_status("Raising DR4B")
    lift_degrees = lift_inches * lift_scale
    lift_moves = [(motor, lift_degrees) for motor in lift_motors]
    if not move_motors(lift_moves, LIFT_SPEED_PERCENT, HOLD):
        show_auto_status("Lift timed out", Color.ORANGE)
        return

    claw_piston.set(CLAW_OPEN_STATE)
    show_auto_status("Cup and pin released", Color.GREEN)


def stop_drive():
    """Stop all four drivetrain motors."""
    driveL1.stop(BRAKE)
    driveL2.stop(BRAKE)
    driveR1.stop(BRAKE)
    driveR2.stop(BRAKE)


def run_timed_drive():
    outrgr_pistons.set(not OUTRIGGER_EXTEND_STATE)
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
    outrgr_pistons.set(OUTRIGGER_EXTEND_STATE)
    wait(200, MSEC)
    stop_drive()
    brain.screen.set_font(FontType.PROP20)
    brain.screen.print_at("Port B: extend commanded", x=65, y=185)


def test_outriggers():
    """Switch port B between both states without starting the drivetrain."""
    state = not OUTRIGGER_EXTEND_STATE
    while True:
        brain.screen.clear_screen(Color.BLACK)
        brain.screen.set_pen_color(Color.WHITE)
        brain.screen.set_font(FontType.PROP20)
        brain.screen.print_at("Outrigger test | A: HIGH, B: LOW", x=20, y=90)
        brain.screen.print_at("Port B: " + ("HIGH" if state else "LOW"), x=20, y=125)

        next_state = state
        while next_state == state:
            if controller.buttonA.pressing():
                next_state = True
            elif controller.buttonB.pressing():
                next_state = False
            wait(20, MSEC)
        outrgr_pistons.set(next_state)
        state = next_state


def read_positions():
    return tuple(motor.position(DEGREES) for motor in recorded_motors)


def stop_recorded_motors():
    stop_drive()
    for motor in lift_motors + (claw_flip,):
        motor.stop(HOLD)


def drive_state(forward, turn):
    if abs(forward) < 5:
        forward = 0
    if abs(turn) < 5:
        turn = 0
    left, right = forward + turn, forward - turn
    scale = 50 / max(100, abs(left), abs(right))
    return left * scale, right * scale


def run_motor(motor, speed, units, stop_mode):
    if speed == 0:
        motor.stop(stop_mode)
    else:
        motor.spin(FORWARD if speed > 0 else REVERSE, abs(speed), units)


class TeachControls:
    def __init__(self):
        self.claw = CLAW_OPEN_STATE is False
        claw_piston.set(self.claw)
        self.extended = False
        self.first_drive_ms = None
        self.flip_home = claw_flip.position(DEGREES)
        self.flip_out = False
        self.x_down = False
        claw_flip.set_velocity(35, PERCENT)

    def retract_outriggers(self):
        outrgr_pistons.set(not OUTRIGGER_EXTEND_STATE)
        self.extended = False
        self.first_drive_ms = None

    def drive(self, now, deploy=False):
        left, right = drive_state(controller.axis3.position(), controller.axis1.position())
        for motors, speed in ((left_drive, left), (right_drive, right)):
            for motor in motors:
                run_motor(motor, speed, PERCENT, BRAKE)

        if deploy and self.first_drive_ms is None and (left or right):
            self.first_drive_ms = now
        if (deploy and self.first_drive_ms is not None and not self.extended
                and now - self.first_drive_ms >= OUTRIGGER_DELAY_MS):
            outrgr_pistons.set(OUTRIGGER_EXTEND_STATE)
            self.extended = True

        lift_speed = 0
        if controller.buttonR1.pressing():
            lift_speed = 40
        elif controller.buttonR2.pressing():
            lift_speed = -40
        for motor in lift_motors:
            run_motor(motor, lift_speed, PERCENT, HOLD)

        if controller.buttonL1.pressing():
            self.claw = True
            claw_piston.set(True)
        elif controller.buttonL2.pressing():
            self.claw = False
            claw_piston.set(False)

        x_down = controller.buttonX.pressing()
        if x_down and not self.x_down:
            self.flip_out = not self.flip_out
            target = self.flip_home + (180 if self.flip_out else 0)
            claw_flip.spin_to_position(target, DEGREES, wait=False)
        self.x_down = x_down


def teach_screen(title, lines):
    screen = brain.screen
    screen.clear_screen(Color.BLACK)
    print_centered(title, FontType.PROP30, Color.RED, 67)
    screen.set_pen_color(Color.WHITE)
    screen.set_font(FontType.PROP20)
    y = 96
    for line in lines:
        screen.print_at(line, x=17, y=y)
        y += 24


def release_button(button):
    while button.pressing():
        wait(20, MSEC)


def capture_sample(route, elapsed, origin, controls):
    positions = read_positions()
    relative = tuple(round(value - zero) for value, zero in zip(positions, origin))
    sample = (elapsed,) + relative + (int(controls.claw), int(controls.extended))
    if route and route[-1][0] == elapsed:
        route[-1] = sample
    else:
        route.append(sample)


def teach_route(controls):
    stop_recorded_motors()
    release_button(controller.buttonA)
    controls.retract_outriggers()
    teach_screen("Teaching route", ("Drive, lift and release the preload.", "A: finish and save   B: cancel"))
    origin = read_positions()
    started = int(brain.timer.time(MSEC))
    route = []
    capture_sample(route, 0, origin, controls)
    while True:
        now = int(brain.timer.time(MSEC))
        elapsed = now - started
        if controller.buttonB.pressing() or elapsed >= MAX_TEACH_MS:
            stop_recorded_motors()
            return None, origin
        if controller.buttonA.pressing():
            stop_recorded_motors()
            wait(120, MSEC)
            capture_sample(route, int(brain.timer.time(MSEC)) - started, origin, controls)
            return route, origin

        controls.drive(now, deploy=True)
        state_changed = (controls.claw != route[-1][-2] or controls.extended != route[-1][-1])
        if state_changed or elapsed - route[-1][0] >= SAMPLE_MS:
            capture_sample(route, elapsed, origin, controls)
        wait(10, MSEC)


def valid_route(route):
    if not 2 <= len(route) <= MAX_ROUTE_ROWS:
        return False
    if route[0][:8] != (0,) * 8 or route[0][-1] != 0:
        return False
    if not 0 < route[-1][0] <= MAX_TEACH_MS + 250:
        return False
    previous_time = -1
    for row in route:
        if len(row) != 10 or row[0] <= previous_time:
            return False
        if any(abs(value) > 200000 for value in row[1:8]) or row[8] not in (0, 1) or row[9] not in (0, 1):
            return False
        previous_time = row[0]
    return True


def save_route(route):
    try:
        if not brain.sdcard.is_inserted():
            return False
        lines = [ROUTE_HEADER]
        lines.extend(",".join(str(value) for value in row) for row in route)
        data = bytearray(("\n".join(lines) + "\n").encode())
        brain.sdcard.savefile(ROUTE_FILE, data)
        return brain.sdcard.loadfile(ROUTE_FILE) == data
    except (OSError, ValueError, TypeError):
        return False


def load_route():
    try:
        if not brain.sdcard.is_inserted() or not brain.sdcard.exists(ROUTE_FILE):
            return None
        if not 0 < brain.sdcard.filesize(ROUTE_FILE) <= 65536:
            return None
        lines = brain.sdcard.loadfile(ROUTE_FILE).decode().strip().split("\n")
        if lines[0].strip() != ROUTE_HEADER or len(lines) > MAX_ROUTE_ROWS + 1:
            return None
        route = [tuple(int(value) for value in line.split(",")) for line in lines[1:]]
        return route if valid_route(route) else None
    except (OSError, ValueError, TypeError, AttributeError):
        return None


def smooth_route(route):
    """Filter encoder positions without moving the start, end, or valve checkpoints."""
    anchors = [0]
    for index in range(1, len(route) - 1):
        if route[index][8:] != route[index - 1][8:]:
            anchors.append(index)
    anchors.append(len(route) - 1)
    result = list(route)
    for start, end in zip(anchors, anchors[1:]):
        for index in range(start + 1, end):
            before = route[max(start, index - 1)]
            row = route[index]
            after = route[min(end, index + 1)]
            # Blend with the line between adjacent points, accounting for sample jitter.
            blend = (row[0] - before[0]) / (after[0] - before[0])
            values = tuple(
                (2 * row[m] + before[m] + blend * (after[m] - before[m])) / 3
                for m in range(1, 8)
            )
            result[index] = (row[0],) + values + row[8:]
    return result


def follow_sample(origin, start, end, fraction, settling=False):
    duration = max(1, end[0] - start[0])
    errors = []
    for index in range(len(recorded_motors)):
        motor = recorded_motors[index]
        a, b = start[index + 1], end[index + 1]
        error = origin[index] + a + (b - a) * fraction - motor.position(DEGREES)
        errors.append(abs(error))
        rpm = (b - a) * 1000 / (6 * duration) + error * (0.85 if settling else 0.65)
        limit = TRACK_MOTORS_LIMITS_RPM[index]
        speed = max(-limit, min(limit, rpm))
        if (settling or a == b) and abs(error) <= TRACK_TOLERANCES[index]:
            speed = 0
        run_motor(motor, speed, RPM, BRAKE if index < 4 else HOLD)
    return errors


def settle_at(origin, row):
    deadline = brain.timer.time(MSEC) + 1500
    while not controller.buttonB.pressing() and brain.timer.time(MSEC) < deadline:
        errors = follow_sample(origin, row, row, 0, settling=True)
        if all(error <= tolerance for error, tolerance in zip(errors, TRACK_TOLERANCES)):
            return True
        wait(20, MSEC)
    return False


def replay_route(route, controls):
    draw_auto_screen()
    show_auto_status("Replaying taught route  |  B: stop")
    origin = read_positions()
    controls.claw = bool(route[0][8])
    claw_piston.set(controls.claw)
    outrgr_pistons.set(not OUTRIGGER_EXTEND_STATE)
    started = brain.timer.time(MSEC)
    try:
        for start, end in zip(route, route[1:]):
            while True:
                now = brain.timer.time(MSEC)
                if controller.buttonB.pressing():
                    return "Replay canceled"
                elapsed = now - started
                if elapsed >= end[0]:
                    break
                fraction = max(0, (elapsed - start[0]) / (end[0] - start[0]))
                errors = follow_sample(origin, start, end, fraction)
                if any(error > limit for error, limit in zip(errors, TRACK_ERROR_LIMITS)):
                    return "Replay stopped: position error"
                update_apex_pulse(now)
                wait(min(20, max(1, int(end[0] - elapsed))), MSEC)

            if start[9] != end[9]:
                controls.extended = bool(end[9])
                outrgr_pistons.set(OUTRIGGER_EXTEND_STATE if controls.extended else not OUTRIGGER_EXTEND_STATE)
            if start[8] != end[8]:
                paused = brain.timer.time(MSEC)
                if not settle_at(origin, end):
                    return "Replay canceled" if controller.buttonB.pressing() else "Claw checkpoint missed"
                started += brain.timer.time(MSEC) - paused
                if controller.buttonB.pressing():
                    return "Replay canceled"
                controls.claw = bool(end[8])
                claw_piston.set(controls.claw)
        if not settle_at(origin, route[-1]):
            return "Replay canceled" if controller.buttonB.pressing() else "Final position missed"
        return "Replay complete"
    finally:
        stop_recorded_motors()
        controls.flip_out = claw_flip.position(DEGREES) - controls.flip_home >= 90


def reset_countdown(route, controls, origin=None):
    controls.retract_outriggers()
    deadline = brain.timer.time(MSEC) + RESET_MS
    armed = False
    a_down = True
    previous_display = None
    message = "A: confirm ready   B: cancel"
    while True:
        now = brain.timer.time(MSEC)
        if controller.buttonB.pressing():
            stop_recorded_motors()
            return "Replay canceled"
        if now >= deadline:
            stop_recorded_motors()
            if not armed:
                return "Reset expired: replay not armed"
            return replay_route(smooth_route(route), controls)

        a_pressed = controller.buttonA.pressing()
        if not armed and a_pressed and not a_down:
            pose = read_positions()
            mechanism_restored = origin is None or all(
                abs(pose[i] - origin[i]) <= TRACK_TOLERANCES[i] for i in range(4, 7)
            )
            sticks_neutral = drive_state(controller.axis3.position(), controller.axis1.position()) == (0, 0)
            mechanisms_released = not (controller.buttonR1.pressing() or controller.buttonR2.pressing()
                                       or controller.buttonX.pressing())
            if mechanism_restored and sticks_neutral and mechanisms_released:
                controls.claw = bool(route[0][8])
                claw_piston.set(controls.claw)
                stop_recorded_motors()
                armed = True
                message = "Armed. Keep clear. B: cancel"
            else:
                message = "Match lift/flip start; release controls"
        a_down = a_pressed
        if not armed:
            controls.drive(now)
        seconds = int((deadline - now + 999) // 1000)
        display = (seconds, message)
        if display != previous_display:
            teach_screen("Reset robot: " + str(seconds) + "s", (
                "Return to start, match heading, reload.",
                reset_position_note(origin),
                message,
            ))
            previous_display = display
        wait(20, MSEC)


def reset_position_note(origin):
    if origin is None:
        return "Manually restore starting lift and flip."
    positions = read_positions()
    return "Lift L %+.0f  R %+.0f  Flip %+.0f deg (aim for 0)" % tuple(
        positions[i] - origin[i] for i in range(4, 7)
    )


def route_pose_points(route, start_pose, drive_scale, turn_scale):
    if start_pose is None or not drive_scale or not turn_scale:
        return None
    x, y, heading = start_pose
    points = [(x, y)]
    for before, after in zip(route, route[1:]):
        left = ((after[1] - before[1]) + (after[2] - before[2])) / 2
        right = ((after[3] - before[3]) + (after[4] - before[4])) / 2
        along = (left + right) / (2 * drive_scale)
        turn = (left - right) / (2 * turn_scale)
        middle = (heading + turn / 2) * pi / 180
        x += along * sin(middle)
        y += along * cos(middle)
        heading += turn
        points.append((x, y))
    return points


def field_pixel(x, y):
    return (302 + round(150 * x / OVERRIDE_FIELD_INCHES),
            221 - round(150 * y / OVERRIDE_FIELD_INCHES))


def show_field_map(points):
    if points:
        lines = ("Appendix A audience view", "Estimated route in white", "Red / blue / neutral goals",
                 "Goal centers are nominal.", "X: summary   B: back")
    else:
        lines = ("Appendix A audience view", "Red / blue / neutral goals", "Set start pose and drive /",
                 "turn calibration for overlay.", "X: summary   B: back")
    teach_screen("Override: 140.41 in square", lines)
    screen = brain.screen
    screen.set_pen_color(Color.WHITE)
    screen.set_fill_color(Color.BLACK)
    screen.draw_rectangle(302, 71, 150, 150)
    colors = {"red": Color.RED, "blue": Color.BLUE, "neutral": Color.YELLOW}
    for x, y, kind in OVERRIDE_GOALS:
        px, py = field_pixel(x, y)
        screen.set_pen_color(colors[kind])
        screen.draw_circle(px, py, 3)
    if points:
        screen.set_pen_color(Color.WHITE)
        for start, end in zip(points, points[1:]):
            if all(0 <= value <= OVERRIDE_FIELD_INCHES for value in start + end):
                x1, y1 = field_pixel(*start)
                x2, y2 = field_pixel(*end)
                if (x1, y1) != (x2, y2):
                    screen.draw_line(x1, y1, x2, y2)


def show_measurements(route, persisted):
    if not route:
        teach_screen("Saved measurements", ("No route in memory or on the SD card.", "B: back"))
        while not controller.buttonB.pressing():
            wait(20, MSEC)
        release_button(controller.buttonB)
        return

    index = 0
    page = 0
    drawn = None
    previous_press = None
    repeat_at = 0
    release_button(controller.buttonY)
    points = route_pose_points(
        smooth_route(route), OVERRIDE_START_POSE,
        DRIVE_MOTOR_DEGREES_PER_INCH, TURN_MOTOR_DEGREES_PER_ROBOT_DEGREE,
    )
    while True:
        if controller.buttonB.pressing():
            release_button(controller.buttonB)
            return
        press = None
        if controller.buttonX.pressing():
            press = "page"
        elif controller.buttonRight.pressing():
            press = 10
        elif controller.buttonLeft.pressing():
            press = -10
        elif controller.buttonUp.pressing():
            press = 1
        elif controller.buttonDown.pressing():
            press = -1

        now = brain.timer.time(MSEC)
        if press is not None and (press != previous_press or (press != "page" and now >= repeat_at)):
            if press == "page":
                page = (page + 1) % 3
            else:
                page = 1
                index = max(0, min(len(route) - 1, index + press))
                repeat_at = now + (250 if press != previous_press else 100)
        previous_press = press

        if drawn != (page, index):
            if page == 0:
                claw_changes = sum(a[8] != b[8] for a, b in zip(route, route[1:]))
                outriggers_at = next((row[0] for row in route if row[9]), None)
                deployment = "No outrigger command recorded" if outriggers_at is None else (
                    "Outrigger command: %.2f s" % (outriggers_at / 1000)
                )
                teach_screen("Saved measurements", (
                    ("SD: " + ROUTE_FILE) if persisted else "Memory only. Insert an SD card to save.",
                    "%d samples | %.2f s | %d claw change(s)" % (len(route), route[-1][0] / 1000, claw_changes),
                    deployment,
                    "X: samples   Up/Down: browse   B: back",
                ))
            elif page == 1:
                row = route[index]
                teach_screen("Sample %d / %d" % (index + 1, len(route)), (
                    "Time %.2f s | encoder degrees from start" % (row[0] / 1000),
                    "Left: %d / %d   Right: %d / %d" % row[1:5],
                    "DR4B: %d / %d   Flip: %d" % row[5:8],
                    "Claw output: %d   Outriggers: %s" % (row[8], "out" if row[9] else "in"),
                    "Up/Down: 1   Left/Right: 10   X: map   B: back",
                ))
            else:
                show_field_map(points)
            drawn = (page, index)
        wait(20, MSEC)


def run_teach_menu():
    controls = TeachControls()
    route = load_route()
    persisted = route is not None
    seen_origin = None
    message = "Saved route loaded" if persisted else "Position the robot and load the preload."
    while True:
        teach_screen("Override teach and replay", (
            message,
            "A: teach  |  Y: measurements",
            "Right: reset and replay saved route",
            "Axis 3/1: drive  |  R1/R2: lift",
            "L1/L2: claw  |  X: flip",
        ))
        while True:
            if controller.buttonA.pressing():
                taught, origin = teach_route(controls)
                if taught and valid_route(taught):
                    route, seen_origin = taught, origin
                    persisted = save_route(route)
                    result = reset_countdown(route, controls, seen_origin)
                    message = result if persisted else result + " (RAM only)"
                else:
                    message = "Teaching canceled or exceeded 30 s"
                release_button(controller.buttonA)
                release_button(controller.buttonB)
                break
            if controller.buttonY.pressing():
                stop_recorded_motors()
                show_measurements(route, persisted)
                break
            if controller.buttonRight.pressing():
                stop_recorded_motors()
                release_button(controller.buttonRight)
                if route:
                    message = reset_countdown(route, controls, seen_origin)
                else:
                    message = "Teach a route before replaying"
                release_button(controller.buttonA)
                release_button(controller.buttonB)
                break
            controls.drive(brain.timer.time(MSEC))
            wait(20, MSEC)


if PROGRAM_MODE == "teach":
    run_teach_menu()
elif PROGRAM_MODE == "outrigger":
    test_outriggers()
else:
    if PROGRAM_MODE == "preset":
        run_scoring()
    elif PROGRAM_MODE == "timed":
        run_timed_drive()
    else:
        teach_screen("Invalid program mode", ("Set PROGRAM_MODE at the top of main.py.",))
    # Keep the final screen and pneumatic commands active until Stop.
    while True:
        wait(20, MSEC)
