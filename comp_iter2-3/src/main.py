"""APEX V5RC comp_iter2-3 with auto_iter5-5. Start with DR4B down and pin loaded.
Calibrate with robot still. Field control starts autonomous, never Run alone.
Contact sensing and post-wall outtrigger clearance require an on-robot check.
"""
from math import pi
from vex import (AxisType, BRAKE, DEGREES, FORWARD, HOLD, MSEC, PERCENT,
                 PRIMARY, REVERSE, Brain, Color, Competition, Controller,
                 DigitalOut, FontType, GearSetting, Inertial, Motor, Ports,
                 TurnType, wait)

QUADRANT = "auto_iter5-5"
WALL_RUN_IN = 23.0
LEFT_TURN_DEG = 90.0               # Assumed left turn; change if route differs.
OUTRIGGER_CLEAR_IN = 6.0           # VERIFY feet clear the wall here.
OUTRIGGER_SETTLE_MS = 260
SCORING_LIFT_SPEED_PCT = 20
SCORING_LIFT_TORQUE_PCT = 25
DRIVER_LIFT_TORQUE_PCT = 50
SCORING_PRELOAD_PRESS_MS = 120
SCORING_RELEASE_HOLD_MS = 300
UNMEASURED_PUSH_IN = 0.0           # Leave zero unless measured; excludes encoder travel.
WHEEL_DIAMETER_IN = 3.25           # Same hardware assumptions as iter6-2.
MOTOR_TURNS_PER_WHEEL_TURN = 1.0
CLAW_OPEN_STATE = False            # L2 opens. Verify before enabling.
OUTRIGGER_EXTEND_STATE = True
DEG_PER_IN = 360 * MOTOR_TURNS_PER_WHEEL_TURN / (pi * WHEEL_DIAMETER_IN)

APPROACH_SPEED_PCT = 10
APPROACH_MAX_IN = 30.0             # Fail closed if there is no confirmed contact.
APPROACH_TIMEOUT_MS = 3200
ARM_AFTER_IN = 0.75
IMPACT_G = 0.20                    # Starting value; tune on the actual robot.
IMPACT_CONFIRM_MS = 100
TICK_MS = 20

class RunFault(Exception):
    pass

class MatchEnded(Exception):
    pass

def clamp(value, low, high):
    return min(high, max(low, value))

def motor_percent(motor, speed, stop_mode):
    if abs(speed) < 0.5:
        motor.stop(stop_mode)
    else:
        motor.spin(FORWARD if speed > 0 else REVERSE, abs(speed), PERCENT)

def angle_error(target, actual):
    return (target - actual + 180) % 360 - 180

class Robot:
    def __init__(self):
        self.brain = Brain()
        self.pad = Controller(PRIMARY)
        self.drive = (Motor(Ports.PORT1, GearSetting.RATIO_6_1, True),
                      Motor(Ports.PORT2, GearSetting.RATIO_6_1, True),
                      Motor(Ports.PORT3, GearSetting.RATIO_6_1, False),
                      Motor(Ports.PORT4, GearSetting.RATIO_6_1, False))
        self.lift = (Motor(Ports.PORT5, GearSetting.RATIO_18_1, False),
                     Motor(Ports.PORT6, GearSetting.RATIO_18_1, True))
        self.flip = Motor(Ports.PORT7, GearSetting.RATIO_18_1, False)
        self.imu = Inertial(Ports.PORT8)
        self.imu_ready = False
        self.claw = DigitalOut(self.brain.three_wire_port.a)
        self.feet = DigitalOut(self.brain.three_wire_port.b)
        self.match = None  # type: Competition | None
        self.flip_home = self.flip.position(DEGREES)
        self.down_position = tuple(motor.position(DEGREES) for motor in self.lift)
        self.flipped = False
        self.x_down = False
        self.feet_extended = False
        self.feet.set(not OUTRIGGER_EXTEND_STATE)
        self.claw.set(not CLAW_OPEN_STATE)
        for motor in self.lift:
            motor.set_stopping(HOLD)
        self.flip.set_stopping(HOLD)

    def now(self):
        return int(self.brain.timer.time(MSEC))

    def page(self, mode, detail, footer=""):
        screen = self.brain.screen
        screen.clear_screen(Color.BLACK)
        screen.draw_rectangle(12, 38, 456, 32, Color(0x112236))
        screen.set_font(FontType.PROP20)
        screen.set_pen_color(Color(0xFF6856))
        screen.print_at("APEX V5RC  /  " + QUADRANT, x=22, y=61)
        screen.set_font(FontType.PROP30)
        if screen.get_string_width(mode) > 440:
            screen.set_font(FontType.PROP20)
        screen.set_pen_color(Color.WHITE)
        screen.print_at(mode, x=18, y=110)
        screen.set_font(FontType.PROP20)
        screen.set_pen_color(Color(0x42E5D1))
        screen.print_at(detail, x=18, y=157)
        screen.set_pen_color(Color.WHITE)
        screen.print_at(footer, x=18, y=211)
        screen.render()

    def tank(self, left, right):
        for i in range(4):
            motor_percent(self.drive[i], left if i < 2 else right, BRAKE)

    def stop(self):
        self.tank(0, 0)
        for motor in self.lift:
            motor.stop(HOLD)
        self.flip.stop(HOLD)

    def extend_feet(self):
        if not self.feet_extended:
            self.feet.set(OUTRIGGER_EXTEND_STATE)
            self.feet_extended = True

    def check_auto(self):
        match = self.match
        if match is not None and (not match.is_enabled() or not match.is_autonomous()):
            raise MatchEnded()
        if not self.imu_ready or not self.imu.installed() or self.imu.is_calibrating():
            raise RunFault("P8 IMU not ready")


    def pause_auto(self, ms, check_lift=False):
        until = self.now() + ms
        while True:
            self.check_auto()
            if check_lift:
                self.check_lift_down()
            if self.now() >= until:
                return
            wait(TICK_MS, MSEC)

    def drive_zero(self):
        if any(not m.installed() for m in self.drive):
            raise RunFault("Check drive P1-P4")
        return tuple(m.position(DEGREES) for m in self.drive)

    def inches(self, zero):
        pos = self.drive_zero()
        d = [pos[i] - zero[i] for i in range(4)]
        if abs(d[0]-d[1]) > DEG_PER_IN*2 or abs(d[2]-d[3]) > DEG_PER_IN*2:
            raise RunFault("Drive encoders disagree")
        return sum(d) / (4*DEG_PER_IN)

    def heading(self):
        return self.imu.heading(DEGREES)

    def hold_down(self):
        for m in self.lift:
            m.stop(HOLD)

    def check_lift_down(self):
        if any(not m.installed() for m in self.lift):
            raise RunFault("Check DR4B P5-P6")
        if any(abs(self.lift[i].position(DEGREES) - self.down_position[i]) > 12 for i in (0, 1)):
            raise RunFault("DR4B moved from down")

    def drive_straight(self, heading, speed):
        error = angle_error(heading, self.heading())
        if abs(error) > 12:
            raise RunFault("Drive off heading")
        correction = clamp(0.9*error, -speed*0.5, speed*0.5)
        self.tank(speed + correction, speed - correction)

    def drive_distance(self, zero, target, heading, timeout):
        started = self.now()
        last_progress = started
        best = self.inches(zero)
        try:
            while True:
                self.check_auto()
                now = self.now()
                distance = self.inches(zero)
                remaining = target - distance
                if remaining <= 0.15:
                    return
                if distance >= best + 0.12:
                    best = distance
                    last_progress = now
                if now-started >= timeout or now-last_progress > 500:
                    raise RunFault("Drive did not reach distance")
                self.drive_straight(heading, clamp(remaining*3, 7, 24))
                wait(TICK_MS, MSEC)
        finally:
            self.tank(0, 0)

    def turn_left(self, start_heading):
        target = (start_heading - LEFT_TURN_DEG) % 360
        deadline = self.now() + 2300
        settled_since = None
        try:
            while self.now() < deadline:
                self.check_auto()
                self.drive_zero()
                error = angle_error(target, self.heading())
                if abs(error) <= 2:
                    self.tank(0, 0)
                    if settled_since is None:
                        settled_since = self.now()
                    if self.now() - settled_since >= 100:
                        return target
                else:
                    settled_since = None
                    turn = clamp(abs(error)*0.44, 7, 27)
                    turn = turn if error > 0 else -turn
                    self.tank(turn, -turn)
                wait(TICK_MS, MSEC)
            raise RunFault("Left turn timed out")
        finally:
            self.tank(0, 0)

    def accel(self):
        return tuple(self.imu.acceleration(a) for a in
                     (AxisType.XAXIS, AxisType.YAXIS, AxisType.ZAXIS))

    def approach_goal(self, heading):
        zero = self.drive_zero()
        baseline = self.accel()
        started = self.now()
        bump_at = None
        peak_speed = 0.0
        recent = []
        try:
            while True:
                self.check_auto()
                now = self.now()
                distance = self.inches(zero)
                if now-started >= APPROACH_TIMEOUT_MS or distance >= APPROACH_MAX_IN:
                    raise RunFault("No confirmed goal contact")
                a = self.accel()
                delta_sq = sum((a[i]-baseline[i])**2 for i in range(3))
                wheel_speed = sum(abs(m.velocity(PERCENT)) for m in self.drive)/4
                # Ignore the launch jerk; feet moved long before this stage.
                armed = distance >= ARM_AFTER_IN and now-started >= 160
                if armed and bump_at is None and delta_sq >= IMPACT_G**2:
                    peak_speed = max(recent) if recent else 0.0
                    if peak_speed >= 4.0:
                        bump_at = now
                if bump_at is not None:
                    if wheel_speed <= peak_speed*0.65:
                        return  # finally brakes before control reaches release.
                    if now-bump_at >= IMPACT_CONFIRM_MS:
                        raise RunFault("Bump without wheel slowdown")
                else:
                    recent.append(wheel_speed)
                    if len(recent) > 6:
                        recent.pop(0)
                    # Follow slow pitch changes, not a sharp impact.
                    baseline = tuple(baseline[i]+0.09*(a[i]-baseline[i])
                                     for i in range(3))
                self.drive_straight(heading, APPROACH_SPEED_PCT)
                wait(TICK_MS, MSEC)
        finally:
            self.tank(0, 0)

    def score_with_lift_down(self):
        self.check_auto()
        self.check_lift_down()
        try:
            for motor in self.lift:
                motor.set_max_torque(SCORING_LIFT_TORQUE_PCT, PERCENT)
                motor.spin(REVERSE, SCORING_LIFT_SPEED_PCT, PERCENT)
            self.pause_auto(SCORING_PRELOAD_PRESS_MS, check_lift=True)
            self.claw.set(CLAW_OPEN_STATE)
            self.pause_auto(SCORING_RELEASE_HOLD_MS, check_lift=True)
        finally:
            self.hold_down()
            for motor in self.lift:
                motor.set_max_torque(DRIVER_LIFT_TORQUE_PCT, PERCENT)

    def autonomous(self):
        while self.match is None:
            wait(TICK_MS, MSEC)
        try:
            self.check_auto()
            if not 0 < LEFT_TURN_DEG <= 135 or not 0 < OUTRIGGER_CLEAR_IN < WALL_RUN_IN:
                raise RunFault("Check route settings")
            self.claw.set(not CLAW_OPEN_STATE)
            self.hold_down()
            self.check_lift_down()
            start_heading = self.heading()
            zero = self.drive_zero()
            self.page("AUTO 5-5", "Clearing wall")
            self.drive_distance(zero, OUTRIGGER_CLEAR_IN, start_heading, 1250)
            self.extend_feet()
            self.pause_auto(OUTRIGGER_SETTLE_MS)
            # The original zero stays in use: wheel travel from any push counts.
            self.drive_distance(zero, WALL_RUN_IN-UNMEASURED_PUSH_IN, start_heading, 2450)
            self.pause_auto(100)
            self.page("AUTO 5-5", "Turning left")
            target = self.turn_left(start_heading)
            self.page("AUTO 5-5", "Creeping toward goal")
            self.approach_goal(target)
            self.score_with_lift_down()
            self.page("AUTO COMPLETE", "Goal contact; claw opened")
        except MatchEnded:
            pass
        except RunFault as exc:
            self.stop()
            self.page("AUTO STOPPED", str(exc))
        finally:
            self.stop()

    def display_driver(self, large):
        screen = self.brain.screen
        screen.clear_screen(Color.BLACK)
        screen.set_pen_color(Color.RED)
        screen.draw_rectangle(14, 36, 452, 192)
        screen.draw_rectangle(22, 44, 436, 176)
        screen.set_font(FontType.PROP60 if large else FontType.PROP40)
        screen.set_pen_color(Color.RED if large else Color.ORANGE)
        width = screen.get_string_width("APEX")
        screen.print_at("APEX", x=(480 - width) // 2, y=132)
        screen.set_font(FontType.PROP30)
        screen.set_pen_color(Color.WHITE)
        label = "V5RC   /   DRIVER"
        width = screen.get_string_width(label)
        screen.print_at(label, x=(480 - width) // 2, y=186)
        screen.render()

    def driver_control(self):
        while self.match is None:
            wait(TICK_MS, MSEC)
        match = self.match
        large = True
        self.display_driver(large)
        next_pulse = self.now() + 300
        self.x_down = self.pad.buttonX.pressing()
        try:
            while match.is_enabled() and match.is_driver_control():
                self.manual()
                now = self.now()
                if now >= next_pulse:
                    large = not large
                    self.display_driver(large)
                    next_pulse = now + 300
                wait(TICK_MS, MSEC)
        finally:
            self.stop()

    def manual(self):
        p = self.pad
        forward, turn = p.axis3.position(), p.axis1.position()
        if max(abs(forward), abs(turn), abs(p.axis2.position()), abs(p.axis4.position())) >= 5:
            self.extend_feet()
        forward = forward if abs(forward) >= 5 else 0
        turn = turn if abs(turn) >= 5 else 0
        # Match GitHub control_iter7-3-2 (8e95fbe): turning takes priority.
        if turn:
            self.tank(turn, -turn)
        else:
            self.tank(forward, forward)
        lift_speed = 70 if p.buttonR1.pressing() else (-70 if p.buttonR2.pressing() else 0)
        for motor in self.lift:
            motor_percent(motor, lift_speed, HOLD)
        if p.buttonL1.pressing():
            self.claw.set(True)
        elif p.buttonL2.pressing():
            self.claw.set(False)
        x_pressed = p.buttonX.pressing()
        if x_pressed and not self.x_down:
            self.flipped = not self.flipped
            angle = self.flip_home + (180 if self.flipped else 0)
            self.flip.spin_to_position(angle, DEGREES, 100, PERCENT, False)
        self.x_down = x_pressed



def main():
    robot = Robot()
    # Set DR4B fully down before launch. Calibration and capture occur at rest.
    robot.hold_down()
    if robot.imu.installed():
        robot.page("CALIBRATING", "Keep robot still")
        robot.imu.calibrate()
        robot.imu_ready = robot.imu.installed() and not robot.imu.is_calibrating()
        if robot.imu_ready:
            robot.imu.set_turn_type(TurnType.RIGHT)
            robot.page("MATCH READY", "DR4B down / load pin")
        else:
            robot.page("IMU NOT READY", "Auto disabled; driver available")
    else:
        robot.page("NO IMU ON P8", "Auto disabled; driver available")
    robot.down_position = tuple(m.position(DEGREES) for m in robot.lift)
    robot.match = Competition(robot.driver_control, robot.autonomous)
    while True:
        wait(50, MSEC)

main()
