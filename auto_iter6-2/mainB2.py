# APEX V5RC | Override preload autonomous | Blue 2
from math import pi
from vex import (BRAKE, DEGREES, FORWARD, HOLD, MSEC, PERCENT, PRIMARY, REVERSE,
                 Brain, Color, Competition, Controller, DigitalOut, FontType, GearSetting,
                 Inertial, Motor, Ports, TorqueUnits, TurnType, wait)

QUADRANT = "Blue 2"
START_LINE = "North wall / 46.66 in from NE"
GOAL_WALL_IN = 23.11
# Check these against the robot before its enabled field test.
WHEEL_DIAMETER_IN = 3.25
MOTOR_TURNS_PER_WHEEL_TURN = 1.0
REAR_TO_PIN_IN = 17.0  # Rear wall contact to pin axis with lift up and claw facing forward.
CLAW_OPEN_STATE = False  # False if L2 opens the claw. True if L1 opens.
OUTRIGGER_EXTEND_STATE = True

LIFT_SPEED_PCT = 30
LIFT_MIN_DEG = 90
LIFT_MAX_DEG = 720
LIFT_TIMEOUT_MS = 3500
LIFT_TORQUE_RISE_NM = 0.20
LIFT_LOAD_MS = 100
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
        self.claw = DigitalOut(self.brain.three_wire_port.a)
        self.feet = DigitalOut(self.brain.three_wire_port.b)
        self.match = None  # type: Competition | None
        self.flip_home = self.flip.position(DEGREES)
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
        screen.set_pen_color(Color(0x58AAF2))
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
        if not self.imu.installed() or self.imu.is_calibrating():
            raise RunFault("P8 IMU missing or busy")

    def read_drive(self, zero):
        travel = [self.drive[i].position(DEGREES) - zero[i] for i in range(4)]
        for i in (0, 2):
            if abs(travel[i] - travel[i+1]) > 35:
                raise RunFault("Drive pair mismatch P%d/P%d" % (i+1, i+2))
        return sum(travel) / 4

    def drive_to(self, target, zero, heading, speed_cap, direction, deploy=False):
        deadline = self.now() + 4300
        previous_at = self.now()
        previous = self.read_drive(zero)
        moving_ms = 0
        last_progress = previous_at
        best = previous
        try:
            while True:
                self.check_auto()
                now = self.now()
                if any(not motor.installed() for motor in self.drive):
                    raise RunFault("Check drive motors P1-P4")
                travel = self.read_drive(zero)
                remaining = (target - travel) * direction
                heading_error = (heading - self.imu.heading(DEGREES) + 180) % 360 - 180
                if abs(heading_error) > 13:
                    raise RunFault("Heading error too large")
                if (travel - best) * direction >= 2:
                    best = travel
                    last_progress = now
                if now - last_progress > 650 or now >= deadline:
                    raise RunFault("Drive stopped making progress")
                if deploy and travel - previous > 0.3:
                    moving_ms += min(2 * TICK_MS, now - previous_at)
                    if moving_ms >= 300:
                        self.extend_feet()
                previous, previous_at = travel, now
                if remaining <= 4:
                    return
                speed = direction * clamp(remaining * 0.12, 6, speed_cap)
                turn = clamp(heading_error * 0.85, -min(6, abs(speed)*0.6), min(6, abs(speed)*0.6))
                self.tank(speed + turn, speed - turn)
                wait(TICK_MS, MSEC)
        finally:
            self.tank(0, 0)

    def raise_to_load(self):
        if any(not motor.installed() for motor in self.lift):
            raise RunFault("Check lift motors P5/P6")
        zero = tuple(motor.position(DEGREES) for motor in self.lift)
        baseline = [None, None]  # type: list[float | None]
        loaded_since = [-1, -1]
        start = self.now()
        try:
            for motor in self.lift:
                motor.spin(FORWARD, LIFT_SPEED_PCT, PERCENT)
            while True:
                self.check_auto()
                now = self.now()
                if any(not motor.installed() for motor in self.lift):
                    raise RunFault("Lift motor disconnected")
                travel = [self.lift[i].position(DEGREES) - zero[i] for i in (0, 1)]
                if abs(travel[0] - travel[1]) > 35 or min(travel) < -10:
                    raise RunFault("Lift moving unevenly")
                if max(travel) >= LIFT_MAX_DEG or now - start >= LIFT_TIMEOUT_MS:
                    raise RunFault("Lift limit without load rise")
                for i in (0, 1):
                    motor = self.lift[i]
                    torque = abs(motor.torque(TorqueUnits.NM))
                    velocity = abs(motor.velocity(PERCENT))
                    moving_baseline = baseline[i]
                    if velocity >= 9 and now - start >= 120:
                        baseline[i] = torque if moving_baseline is None else min(moving_baseline, torque)
                    loaded = (moving_baseline is not None and velocity < 5
                              and torque - moving_baseline >= LIFT_TORQUE_RISE_NM)
                    if not loaded:
                        loaded_since[i] = -1
                    elif loaded_since[i] < 0:
                        loaded_since[i] = now
                if loaded_since[0] >= 0 and loaded_since[1] >= 0:
                    if now - max(loaded_since) >= LIFT_LOAD_MS:
                        if min(travel) < LIFT_MIN_DEG:
                            raise RunFault("Early lift obstruction")
                        return
                elif now - max(loaded_since) >= 2 * LIFT_LOAD_MS and max(loaded_since) >= 0:
                    raise RunFault("One lift motor loaded first")
                if now - start >= 450 and min(travel) < 12:
                    raise RunFault("Lift did not start moving")
                wait(TICK_MS, MSEC)
        finally:
            for motor in self.lift:
                motor.stop(HOLD)

    def autonomous(self):
        while self.match is None:
            wait(TICK_MS, MSEC)
        try:
            self.check_auto()
            self.imu.set_turn_type(TurnType.RIGHT)
            heading = self.imu.heading(DEGREES)
            zero = tuple(motor.position(DEGREES) for motor in self.drive)
            approach_inches = GOAL_WALL_IN - REAR_TO_PIN_IN
            if not 3.0 <= approach_inches <= 20.0 or WHEEL_DIAMETER_IN <= 0 or MOTOR_TURNS_PER_WHEEL_TURN <= 0:
                raise RunFault("Check wheel and pin geometry")
            degrees_per_inch = 360 * MOTOR_TURNS_PER_WHEEL_TURN / (pi * WHEEL_DIAMETER_IN)
            target = approach_inches * degrees_per_inch
            depart = min(3.5, approach_inches * 0.72) * degrees_per_inch
            self.claw.set(not CLAW_OPEN_STATE)
            self.page("AUTONOMOUS", "Leaving the wall", START_LINE)
            self.drive_to(depart, zero, heading, 6.5, 1, deploy=True)
            if not self.feet_extended:
                raise RunFault("Feet did not deploy on departure")
            self.page("AUTONOMOUS", "Raising DR4B", "Waiting for both motors to load")
            self.raise_to_load()
            self.page("AUTONOMOUS", "Lining up the pin", "Slow approach")
            self.drive_to(target, zero, heading, 11, 1)
            wait(140, MSEC)
            self.check_auto()
            actual = self.read_drive(zero)
            error = (heading - self.imu.heading(DEGREES) + 180) % 360 - 180
            if abs(actual - target) > degrees_per_inch * 0.35 or abs(error) > 4:
                raise RunFault("Position outside release tolerance")
            self.claw.set(CLAW_OPEN_STATE)
            self.page("AUTONOMOUS", "Claw opened", "Backing away from the goal")
            wait(300, MSEC)
            backup = max(depart, target - 2.0 * degrees_per_inch)
            self.drive_to(backup, zero, heading, 9, -1)
            self.page("COMPLETE", "Preload routine finished", QUADRANT)
        except MatchEnded:
            pass
        except RunFault as error:
            self.stop()
            self.page("STOPPED", str(error), "Check the robot before retrying")
        finally:
            self.stop()

    def driver_control(self):
        while self.match is None:
            wait(TICK_MS, MSEC)
        match = self.match
        self.page("DRIVER", "Arcade drive", "R1/R2 Lift    L1/L2 Claw    X Flip")
        self.x_down = self.pad.buttonX.pressing()
        try:
            while match.is_enabled() and match.is_driver_control():
                self.manual()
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
        left, right = forward + turn, forward - turn
        scale = 100 / max(100, abs(left), abs(right))
        self.tank(left*scale, right*scale)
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
    robot.page("MATCH READY", START_LINE, "Waiting for field control")
    robot.match = Competition(robot.driver_control, robot.autonomous)
    while True:
        wait(50, MSEC)


main()
