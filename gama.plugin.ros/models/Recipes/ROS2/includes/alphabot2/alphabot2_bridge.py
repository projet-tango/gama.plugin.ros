#!/usr/bin/env python3
"""cmd_vel -> motors, for a Waveshare AlphaBot2-Pi.

The AlphaBot2 has no ROS driver. This node is the smallest one that lets a ROS 2 controller -- GAMA's
ros_moving skill with the 'alphabot2' profile, a teleop, Nav2 -- drive it: it subscribes to cmd_vel
(geometry_msgs/msg/Twist), splits it into a left and a right wheel speed, and sets the PWM of the
TB6612FNG driver accordingly. Open loop: the robot has no encoder, so nothing checks that the wheels
actually turn at that speed, which is why the two speed parameters below must be calibrated (see
README.md).

Run it in the namespace GAMA expects, here /alphabot2:

    python3 alphabot2_bridge.py --ros-args -r __ns:=/alphabot2

It stops the motors when no command arrived for 'watchdog' seconds, and when it exits.

Pins are the BCM numbers of Waveshare's own AlphaBot2.py demo. If a wheel turns backwards, set
invert_left or invert_right rather than rewiring.
"""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

import RPi.GPIO as GPIO  # on a Pi 5, or Ubuntu 24.04: `pip install rpi-lgpio`, a drop-in replacement


def table_problem(duties, speeds, name):
    """What is wrong with a speed table, for the person who wrote the parameter file; None if nothing."""
    if len(duties) != len(speeds):
        return f'duty_table has {len(duties)} values but {name} has {len(speeds)}: one speed per duty cycle'
    if len(duties) < 2:
        return f'duty_table and {name} need two values at least'
    for i in range(1, len(duties)):
        if duties[i] <= duties[i - 1]:
            return f'duty_table must go up: {duties}'
        if speeds[i] <= speeds[i - 1]:
            return (f'{name} must go up with the duty cycle, but {speeds[i - 1]} m/s at {duties[i - 1]} % is '
                    f'followed by {speeds[i]} m/s at {duties[i]} %: measure again')
    return None


class AlphaBot2Bridge(Node):

    def __init__(self):
        super().__init__('alphabot2_bridge')
        param = lambda name, default: self.declare_parameter(name, default).value
        # --- geometry and speed: measure and calibrate these on YOUR robot -------------------------------
        self.wheel_separation = param('wheel_separation', 0.09)   # m, centre to centre of the two wheels
        # The speed of a gear motor is not proportional to its power: it rises steeply above the power where the
        # wheel starts, then flattens. And no two motors are the same. So each wheel has a table: at the duty
        # cycles of duty_table (%), it goes at the speeds of left_speeds / right_speeds (m/s), measured with
        # alphabot2_duty_test.py; in between, the speed is interpolated. The defaults are a guess.
        self.duty_table = [float(x) for x in param('duty_table', [30.0, 100.0])]
        self.left_speeds = [float(x) for x in param('left_speeds', [0.0, 1.0])]
        self.right_speeds = [float(x) for x in param('right_speeds', [0.0, 1.0])]
        for name, speeds in (('left_speeds', self.left_speeds), ('right_speeds', self.right_speeds)):
            problem = table_problem(self.duty_table, speeds, name)
            if problem:
                raise SystemExit(problem)
        # A DC gear motor does not start below some duty cycle: friction and the caster eat the torque, and
        # turning in place needs the most. Find it with alphabot2_duty_test.py (see README.md). Slower than
        # min_duty allows, the wheel is pulsed: driven at min_duty during part of every pulse_period, stopped
        # the rest of it, so that it turns at the speed asked for on average.
        self.min_duty = param('min_duty', 30.0)                   # %, the smallest duty that turns the robot
        self.pulse_period = param('pulse_period', 0.5)            # s
        # Each pulse loses the time the wheel takes to start moving: pulse_start is added to each one
        self.pulse_start = param('pulse_start', 0.0)              # s
        # --- wiring, from Waveshare's AlphaBot2.py: A drives the left wheel, B the right one -------------
        self.ain1, self.ain2, self.ena = param('ain1', 12), param('ain2', 13), param('ena', 6)
        self.bin1, self.bin2, self.enb = param('bin1', 20), param('bin2', 21), param('enb', 26)
        self.invert_left = param('invert_left', False)
        self.invert_right = param('invert_right', False)
        pwm_frequency = param('pwm_frequency', 500)
        # --- safety --------------------------------------------------------------------------------------
        self.watchdog = param('watchdog', 0.5)                    # s without command before stopping

        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        for pin in (self.ain1, self.ain2, self.ena, self.bin1, self.bin2, self.enb):
            try:
                # initial=LOW: motors off from the start, and rpi-lgpio does not need to read the pin first
                GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)
            except Exception as e:
                raise SystemExit(
                    f'cannot drive GPIO{pin} ({e}). Another process holds it: is another bridge, or '
                    f'alphabot2_duty_test.py, running here or in another container? `gpioinfo` on the Pi names '
                    f'who uses each line. In a container, also check that the right /dev/gpiochip* is passed '
                    f'(RPI_LGPIO_CHIP picks it).')
        self.pwm_left = GPIO.PWM(self.ena, pwm_frequency)
        self.pwm_right = GPIO.PWM(self.enb, pwm_frequency)
        self.pwm_left.start(0)
        self.pwm_right.start(0)

        # Reliable, like the 'cmd_qos' of the profiles: a dropped command is a command the robot never hears
        self.create_subscription(Twist, 'cmd_vel', self.on_command, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.last_command = None
        self.create_timer(0.1, self.check_watchdog)
        # PWM of a pulsed wheel -> [duty while on, fraction of the time on, rounding carried over, ticks on in
        # this period]. A period is pulse_ticks ticks of the 10 ms timer.
        self.pulses = {}
        self.pulse_on = {}     # PWM of a pulsed wheel -> whether it is on right now
        self.pulse_ticks = max(2, round(self.pulse_period / 0.01))
        self.tick = 0
        self.create_timer(0.01, self.pulse)
        self.get_logger().info(
            f'listening on {self.get_namespace().rstrip("/")}/cmd_vel; wheel_separation={self.wheel_separation} m, '
            f'min_duty={self.min_duty} %, duty_table={self.duty_table} %, left_speeds={self.left_speeds} m/s, '
            f'right_speeds={self.right_speeds} m/s, pulse_period={self.pulse_period} s, '
            f'pulse_start={self.pulse_start} s')

    def on_command(self, msg: Twist):
        # Differential drive: ROS turns counter-clockwise for a positive angular.z, so the right wheel goes faster
        v, w = msg.linear.x, msg.angular.z
        left = v - w * self.wheel_separation / 2.0
        right = v + w * self.wheel_separation / 2.0
        self.set_wheel(left, self.left_speeds, self.ain1, self.ain2, self.pwm_left, self.invert_left)
        self.set_wheel(right, self.right_speeds, self.bin1, self.bin2, self.pwm_right, self.invert_right)
        self.last_command = time.monotonic()

    def set_wheel(self, speed, speeds, in1, in2, pwm, invert):
        forward = (speed >= 0) != invert
        GPIO.output(in1, GPIO.LOW if forward else GPIO.HIGH)
        GPIO.output(in2, GPIO.HIGH if forward else GPIO.LOW)
        duty, fraction = self.duty(speed, speeds)
        if fraction < 1.0:                            # pulse() switches it on and off
            entry = self.pulses.get(pwm)
            if entry:
                entry[0], entry[1] = duty, fraction
            else:
                self.pulses[pwm] = [duty, fraction, 0.0, round(fraction * self.pulse_ticks)]
        else:
            self.pulses.pop(pwm, None)
            self.pulse_on.pop(pwm, None)
            pwm.ChangeDutyCycle(duty)

    def duty(self, speed, speeds):
        """(duty cycle in %, fraction of the time it is applied) for a wheel to turn at speed m/s.

        0 stays 0. Otherwise the duty cycle of the wheel's table at that speed, interpolated between two
        measures, extrapolated from the last two above them, up to 100 %. Below min_duty, min_duty during the
        fraction of the time that gives that speed on average."""
        s = abs(speed)
        if s < 1e-4:
            return 0.0, 1.0
        duties = self.duty_table
        if s <= speeds[0]:
            duty = duties[0]
        else:
            i = 1
            while i < len(speeds) - 1 and s > speeds[i]:
                i += 1
            duty = duties[i - 1] + (duties[i] - duties[i - 1]) * (s - speeds[i - 1]) / (speeds[i] - speeds[i - 1])
        if duty >= self.min_duty:
            return min(100.0, duty), 1.0
        slowest = self.speed_at(self.min_duty, speeds)
        if slowest <= s or slowest <= 0.0:
            return self.min_duty, 1.0
        return self.min_duty, s / slowest

    def speed_at(self, duty, speeds):
        # The speed of the wheel's table at a duty cycle: interpolated, or extrapolated from the nearest two
        duties = self.duty_table
        i = 1
        while i < len(duties) - 1 and duty > duties[i]:
            i += 1
        return speeds[i - 1] + (speeds[i] - speeds[i - 1]) * (duty - duties[i - 1]) / (duties[i] - duties[i - 1])

    def pulse(self):
        # Every 10 ms: a pulsed wheel is on during the first ticks of each period, as many as its fraction asks.
        # That number is rounded, and the rounding carried over to the next period, so that the average is
        # right. Both wheels share the same periods, so that they push together when the robot turns on the spot.
        if not self.pulses:
            self.tick = 0
            return
        slot = self.tick % self.pulse_ticks
        self.tick += 1
        for pwm, entry in self.pulses.items():
            duty, fraction, carry, ticks_on = entry
            if slot == 0:
                wanted = min(float(self.pulse_ticks), fraction * self.pulse_ticks + self.pulse_start / 0.01) + carry
                ticks_on = entry[3] = round(wanted)
                entry[2] = wanted - ticks_on
            on = slot < ticks_on
            if self.pulse_on.get(pwm) != on:
                pwm.ChangeDutyCycle(duty if on else 0.0)
                self.pulse_on[pwm] = on

    def stop(self):
        self.pulses.clear()
        self.pulse_on.clear()
        self.pwm_left.ChangeDutyCycle(0)
        self.pwm_right.ChangeDutyCycle(0)

    def check_watchdog(self):
        if self.last_command is not None and time.monotonic() - self.last_command > self.watchdog:
            self.stop()
            self.last_command = None
            self.get_logger().info('no command for %.1f s: stopped' % self.watchdog)


def main():
    rclpy.init()
    node = AlphaBot2Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        # Drop the PWM objects BEFORE cleanup: rpi-lgpio stops them again when they are garbage collected,
        # which fails noisily once cleanup has closed the chip
        node.pwm_left = node.pwm_right = None
        GPIO.cleanup()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
