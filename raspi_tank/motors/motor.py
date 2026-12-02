"""Two-track motor driver (L298N style: EN = PWM speed, IN1/IN2 = direction).

Hardware-optional: without RPi.GPIO the commands are only stored, so the rest of the
code runs on a laptop.
"""
import logging
import threading

try:
    import RPi.GPIO as GPIO
    HAS_GPIO = True
except Exception:
    HAS_GPIO = False

from raspi_tank.config import motor as motor_conf

log = logging.getLogger('Motor')


def _clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


class Motor:
    """drive(left, right) with each value in [-1, 1], + = forward, for the physical tracks."""

    def __init__(self, conf=motor_conf):
        self.conf = conf
        self._lock = threading.Lock()
        self.left = 0.0
        self.right = 0.0
        if conf.get('swap_sides', False):
            self._pins = {'left': conf['right_pins'], 'right': conf['left_pins']}
        else:
            self._pins = {'left': conf['left_pins'], 'right': conf['right_pins']}
        self._invert = {'left': conf.get('invert_left', False), 'right': conf.get('invert_right', False)}
        self._pwm = {}
        self._last = {'left': None, 'right': None}
        if HAS_GPIO:
            GPIO.setwarnings(False)
            GPIO.setmode(GPIO.BCM)
            for side, pins in self._pins.items():
                for p in pins.values():
                    GPIO.setup(p, GPIO.OUT, initial=GPIO.LOW)
                pwm = GPIO.PWM(pins['en'], conf.get('pwm_frequency_hz', 1000))
                pwm.start(0)
                self._pwm[side] = pwm
        log.info('Motor initialized (GPIO=%s, swap_sides=%s)', HAS_GPIO, conf.get('swap_sides', False))

    def duty_for(self, value):
        """Duty cycle (%) for a command magnitude in [0, 1]."""
        mag = abs(value)
        if mag < 1e-3:
            return 0.0
        min_duty = self.conf.get('min_duty', 0)
        return min_duty + (100.0 - min_duty) * mag

    def _apply(self, side, value):
        if self._invert[side]:
            value = -value
        duty = round(self.duty_for(value), 1)
        direction = 0 if duty == 0 else (1 if value > 0 else -1)
        state = (direction, duty)
        if state == self._last[side]:
            return
        self._last[side] = state
        if not HAS_GPIO:
            return
        pins = self._pins[side]
        GPIO.output(pins['in_1'], GPIO.HIGH if direction > 0 else GPIO.LOW)
        GPIO.output(pins['in_2'], GPIO.HIGH if direction < 0 else GPIO.LOW)
        self._pwm[side].ChangeDutyCycle(duty)

    def drive(self, left, right):
        left, right = _clamp(left), _clamp(right)
        with self._lock:
            self.left, self.right = left, right
            self._apply('left', left)
            self._apply('right', right)

    # Compatibility with the previous API (full speed, no ramp). Prefer DriveController.
    def move_forward(self):
        self.drive(1.0, 1.0)

    def move_backward(self):
        self.drive(-1.0, -1.0)

    def move_left(self):
        self.drive(-1.0, 1.0)

    def move_right(self):
        self.drive(1.0, -1.0)

    def stop(self):
        self.drive(0.0, 0.0)

    def cleanup(self):
        self.stop()
        if HAS_GPIO:
            for pwm in self._pwm.values():
                pwm.stop()
            pins = [p for side in self._pins.values() for p in side.values()]
            GPIO.cleanup(pins)
        log.info('Motor released')
