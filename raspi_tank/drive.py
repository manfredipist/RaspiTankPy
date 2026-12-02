"""DriveController: the single owner of the motors.

Inputs: teleoperation commands (throttle, turn in [-1, 1], from keyboard or gamepad) or an
automatic task (360 degree scan, calibrations). Applied every loop:
  * dead-man: without fresh commands the robot stops
  * safety: sensor loop stalled -> stop; obstacle in the robot's path, seen by any of the bumper
    lasers -> forward motion blocked only
  * arcade -> track mixing and slew-rate limiting
"""
import logging
import math
import threading
import time

from raspi_tank.config import drive as drive_conf, lasers as lasers_conf, safety as safety_conf

log = logging.getLogger('Drive')


def _clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


def mix(throttle, turn):
    """Arcade to tank: turn > 0 = counter-clockwise (left)."""
    left, right = throttle - turn, throttle + turn
    m = max(1.0, abs(left), abs(right))
    return left / m, right / m


def stop_ranges_cm(mounts, fov_deg, safety):
    """Per laser, the reading [cm] under which the obstacle it sees is in the robot's path
    (within path_half_width_m of the axis) and closer than front_stop_cm to the bumper.

    The centre laser simply gets front_stop_cm. A laser turned outwards sees the corridor only
    close to the bumper, so its threshold is shorter. The cone edge nearest to straight ahead is
    used (the worst case). Lasers that do not look forward do not guard forward motion.
    """
    stop = safety['front_stop_cm'] / 100.0
    half_width = safety.get('path_half_width_m', 0.12)
    bumper = max(m[0] for m in mounts.values())
    half_fov = math.radians(fov_deg) / 2.0
    out = {}
    for name, (mx, my, ma) in mounts.items():
        a = math.radians(ma)
        a = math.copysign(max(0.0, abs(a) - half_fov), a)
        c, s = math.cos(a), math.sin(a)
        if c < 0.2:
            continue
        r = (stop + bumper - mx) / c
        if abs(s) > 1e-6:
            r = min(r, max(0.0, (half_width - my * math.copysign(1.0, s)) / abs(s)))
        out[name] = round(r * 100.0, 1)
    return out


def _approach(current, target, max_step):
    if target > current:
        return min(target, current + max_step)
    return max(target, current - max_step)


class DriveController:
    def __init__(self, motor, hub=None, imu=None, conf=drive_conf, safety=safety_conf,
                 lasers=lasers_conf):
        self.motor = motor
        self.hub = hub
        self.imu = imu
        self.conf = conf
        self.safety = safety
        self._lock = threading.Lock()
        self._cmd = (0.0, 0.0)
        self._cmd_t = 0.0
        self.source = None
        self.speed_limit = conf.get('default_speed_limit', 0.7)
        self._task = None
        self.last_task_result = None
        self.applied = (0.0, 0.0)
        self.stop_cm = stop_ranges_cm(lasers['mounts'], lasers['fov_deg'], safety)
        self.blocked = False
        self.blocked_by = None
        self.fault = None
        self._moving_since = None
        self._idle_since = time.monotonic()
        self._stopped = False

    # ------------------------------------------------------------------ commands
    def teleop(self, throttle, turn, source='gui'):
        throttle = _clamp(float(throttle))
        turn = _clamp(float(turn))
        with self._lock:
            if self._task is not None and (abs(throttle) > 0.15 or abs(turn) > 0.15):
                self._finish_task_locked({'ok': False, 'error': 'annullato da comando manuale'})
            self._cmd = (throttle, turn)
            self._cmd_t = time.monotonic()
            if abs(throttle) > 0.01 or abs(turn) > 0.01:
                self.source = source

    def stop(self):
        with self._lock:
            self._cmd = (0.0, 0.0)
            self._cmd_t = 0.0
            if self._task is not None:
                self._finish_task_locked({'ok': False, 'error': 'fermato'})

    def set_speed_limit(self, value):
        with self._lock:
            self.speed_limit = _clamp(float(value), 0.1, 1.0)

    def start_task(self, task):
        with self._lock:
            if self._task is not None:
                self._finish_task_locked({'ok': False, 'error': 'sostituito da %s' % task.label})
            self._cmd = (0.0, 0.0)
            task.drive = self
            self._task = task
            task.start(time.monotonic())
        log.info('Task started: %s', task.label)

    def _finish_task_locked(self, result):
        task, self._task = self._task, None
        if task is None:
            return
        try:
            task.cancel()
        except Exception:
            log.exception('Task cancel failed')
        result = dict(result, name=task.name, label=task.label, t=time.time())
        self.last_task_result = result
        log.info('Task %s finished: %s', task.name, result)

    @property
    def task(self):
        t = self._task
        return t.status() if t is not None else None

    # ------------------------------------------------------------------ state for other modules
    def linear(self):
        """Mean track command actually applied, [-1, 1]."""
        left, right = self.applied
        return (left + right) / 2.0

    def motors_on(self):
        return self.applied != (0.0, 0.0)

    def is_still(self):
        """True when the motors have been off for more than one second."""
        return self.applied == (0.0, 0.0) and time.monotonic() - self._idle_since > 1.0

    # ------------------------------------------------------------------ loop
    def run(self):
        log.info('Drive loop started')
        period = 1.0 / self.conf.get('loop_hz', 50)
        last = time.monotonic()
        while not self._stopped:
            now = time.monotonic()
            try:
                self.step(now, now - last)
            except Exception:
                log.exception('Drive loop error')
                self.motor.stop()
            last = now
            time.sleep(max(0.0, period - (time.monotonic() - now)))
        self.motor.stop()

    def step(self, now, dt):
        task = self._task
        if task is not None:
            try:
                out = task.step(now, dt)
            except Exception as e:
                log.exception('Task %s failed', task.name)
                out = None
                task.result = {'ok': False, 'error': str(e)}
            if out is None:
                with self._lock:
                    if self._task is task:
                        self._finish_task_locked(task.result or {'ok': True})
                throttle = turn = 0.0
            else:
                throttle, turn = out
        else:
            with self._lock:
                (throttle, turn), t, limit = self._cmd, self._cmd_t, self.speed_limit
            if now - t > self.conf.get('deadman_timeout_s', 0.4):
                throttle = turn = 0.0
            else:
                throttle, turn = throttle * limit, turn * limit

        self.fault = None
        if self.hub is not None and now - self.hub.last_update_time() > self.safety['sensor_timeout_s']:
            self.fault = 'sensori fermi'
            throttle = turn = 0.0
        self.blocked_by = None
        if self.hub is not None:
            for name, laser in self.hub.lasers.items():
                limit = self.stop_cm.get(name)
                d = laser.distance if laser is not None else None
                if limit is not None and d is not None and d < limit:
                    self.blocked_by = name
                    break
        self.blocked = self.blocked_by is not None
        if self.blocked and throttle > 0:
            throttle = 0.0

        left, right = mix(throttle, turn)
        if left == 0.0 and right == 0.0:
            al = ar = 0.0          # stopping is never rate limited
        else:
            step = self.conf.get('slew_per_s', 4.0) * max(dt, 1e-3)
            al = _approach(self.applied[0], left, step)
            ar = _approach(self.applied[1], right, step)
        self.applied = (al, ar)
        if al == 0.0 and ar == 0.0:
            if self._moving_since is not None:
                self._idle_since = now
            self._moving_since = None
        elif self._moving_since is None:
            self._moving_since = now
        self.motor.drive(al, ar)

    def close(self):
        self._stopped = True
        self.stop()
        self.motor.stop()

    def snapshot(self):
        with self._lock:
            cmd = self._cmd
            fresh = time.monotonic() - self._cmd_t < self.conf.get('deadman_timeout_s', 0.4)
            return {
                'cmd': [round(cmd[0], 2), round(cmd[1], 2)] if fresh else [0, 0],
                'tracks': [round(self.applied[0], 2), round(self.applied[1], 2)],
                'limit': round(self.speed_limit, 2),
                'source': self.source if fresh else None,
                'blocked': self.blocked,
                'blocked_by': self.blocked_by,
                'fault': self.fault,
                'task': self.task,
                'result': self.last_task_result,
            }


# ---------------------------------------------------------------------- automatic tasks
class Task:
    name = 'task'
    label = 'Task'

    def __init__(self):
        self.result = None
        self.progress = 0.0

    def start(self, now):
        self.t0 = now

    def step(self, now, dt):
        """Return (throttle, turn) or None when finished (set self.result)."""
        raise NotImplementedError

    def cancel(self):
        pass

    def status(self):
        return {'name': self.name, 'label': self.label, 'progress': round(self.progress, 2)}


class SpinTask(Task):
    """Rotate in place by angle_deg (CCW) at rate_dps, closing the loop on the gyro."""
    name = 'spin'
    label = 'Rotazione'

    def __init__(self, imu, angle_deg=360.0, rate_dps=40.0, initial_turn=0.45):
        super().__init__()
        self.imu = imu
        self.angle = math.radians(angle_deg)
        self.rate = math.radians(rate_dps)
        self.turn = initial_turn
        self.done = 0.0
        self._prev = None
        self._rate_f = 0.0

    def start(self, now):
        super().start(now)
        self._prev = math.radians(self.imu.yaw_gyro)
        self.timeout = self.angle / self.rate * 3 + 5

    def step(self, now, dt):
        yaw = math.radians(self.imu.yaw_gyro)
        d = (yaw - self._prev + math.pi) % (2 * math.pi) - math.pi
        self._prev = yaw
        self.done += d
        if dt > 0:
            self._rate_f += 0.3 * (d / dt - self._rate_f)
        self.progress = max(0.0, min(1.0, self.done / self.angle))
        elapsed = now - self.t0
        if self.done >= self.angle:
            self.result = {'ok': True}
            return None
        if elapsed > self.timeout:
            self.result = {'ok': False, 'error': 'tempo scaduto (ruotato %.0f°)' % math.degrees(self.done)}
            return None
        if elapsed > 3.0 and self.done < math.radians(10):
            self.result = {'ok': False, 'error': 'il robot non ruota: cingoli bloccati o batteria scarica?'}
            return None
        if elapsed > 0.6:   # let the tracks start before adapting
            self.turn = max(0.15, min(1.0, self.turn + 0.25 * (self.rate - self._rate_f) * dt))
        return 0.0, self.turn


class ScanTask(SpinTask):
    name = 'scan360'
    label = 'Scansione 360°'

    def __init__(self, imu, rate_dps=40.0):
        super().__init__(imu, angle_deg=370.0, rate_dps=rate_dps)


class MagCalibrationTask(Task):
    """One slow turn in pulses; field samples are taken only in the pauses with the motors off,
    so the field of the motor currents does not end up in the calibration."""
    name = 'calib_mag'
    label = 'Calibrazione magnetometro'
    ON_S, OFF_S = 0.45, 0.4

    def __init__(self, imu, angle_deg=380.0, turn=0.55):
        super().__init__()
        self.imu = imu
        self.angle = math.radians(angle_deg)
        self.turn = turn
        self.done = 0.0

    def start(self, now):
        super().start(now)
        self._prev = math.radians(self.imu.yaw_gyro)
        self._pulse_start_done = 0.0
        self._phase_end = now + self.ON_S
        self._on = True
        self.imu.start_collect('mag')

    def step(self, now, dt):
        yaw = math.radians(self.imu.yaw_gyro)
        self.done += (yaw - self._prev + math.pi) % (2 * math.pi) - math.pi
        self._prev = yaw
        self.progress = max(0.0, min(1.0, self.done / self.angle))
        if self.done >= self.angle:
            self.result = self.imu.calibrate_mag_from(self.imu.stop_collect())
            return None
        if now - self.t0 > 90:
            self.result = {'ok': False, 'error': 'tempo scaduto (ruotato %.0f°)' % math.degrees(self.done)}
            return None
        if now >= self._phase_end:
            if self._on:
                self._on, self._phase_end = False, now + self.OFF_S
            else:
                if self.done - self._pulse_start_done < math.radians(6):
                    self.turn = min(1.0, self.turn + 0.08)      # carpet / low battery: push harder
                    if self.turn >= 1.0 and now - self.t0 > 8 and self.done < math.radians(10):
                        self.result = {'ok': False, 'error': 'il robot non ruota: cingoli bloccati o batteria scarica?'}
                        return None
                self._pulse_start_done = self.done
                self._on, self._phase_end = True, now + self.ON_S
        return (0.0, self.turn) if self._on else (0.0, 0.0)

    def cancel(self):
        self.imu.stop_collect()


class SpeedCalibrationTask(Task):
    """Measure the real track speed against a wall: range taken standing still before and after
    a short straight drive (no cone/motion effects), then drive back to the start."""
    name = 'calib_speed'
    label = 'Calibrazione velocità'
    CMD, DRIVE_S = 0.6, 1.2

    def __init__(self, front_laser, pose, min_range=0.5, max_range=2.5):
        super().__init__()
        self.laser = front_laser
        self.pose = pose
        self.min_range, self.max_range = min_range, max_range

    def start(self, now):
        super().start(now)
        self.phase, self.phase_t = 'measure0', now
        self.samples = []
        self.r0 = None
        self.integral = 0.0
        self._last_ts = None

    def _sample(self):
        ts = self.laser.timestamp
        if ts != self._last_ts and self.laser.distance is not None:
            self._last_ts = ts
            self.samples.append(self.laser.distance / 100.0)

    def _goto(self, phase, now):
        self.phase, self.phase_t = phase, now
        self.samples = []

    def step(self, now, dt):
        el = now - self.phase_t
        if self.phase == 'measure0':
            self.progress = 0.1
            self._sample()
            if el > 0.7:
                if len(self.samples) < 5:
                    self.result = {'ok': False, 'error': 'nessun muro davanti (serve tra 50 cm e 2.5 m)'}
                    return None
                self.r0 = sorted(self.samples)[len(self.samples) // 2]
                if not self.min_range <= self.r0 <= self.max_range:
                    self.result = {'ok': False, 'error': 'muro a %.2f m: mettilo tra 50 cm e 2.5 m davanti' % self.r0}
                    return None
                self._goto('forward', now)
            return 0.0, 0.0
        if self.phase == 'forward':
            self.progress = 0.1 + 0.4 * min(1.0, el / self.DRIVE_S)
            self.integral += self.drive.linear() * dt
            if self.drive.blocked:
                self.result = {'ok': False, 'error': 'troppo vicino al muro'}
                return None
            if el >= self.DRIVE_S:
                self._goto('settle', now)
                return 0.0, 0.0
            return self.CMD, 0.0
        if self.phase == 'settle':
            self.integral += self.drive.linear() * dt
            if el > 0.5:
                self._goto('measure1', now)
            return 0.0, 0.0
        if self.phase == 'measure1':
            self.progress = 0.6
            self._sample()
            if el > 0.7:
                if len(self.samples) < 5 or self.integral <= 0.05:
                    self.result = {'ok': False, 'error': 'misura non valida'}
                    return None
                r1 = sorted(self.samples)[len(self.samples) // 2]
                speed = (self.r0 - r1) / self.integral
                if speed <= 0.02:
                    self.result = {'ok': False, 'error': 'il robot non si è mosso (%.0f cm)' % ((self.r0 - r1) * 100)}
                    return None
                self.pose.set_speed(speed)
                self.result = {'ok': True, 'speed_mps': round(speed, 3), 'moved_cm': round((self.r0 - r1) * 100, 1)}
                self._goto('back', now)
            return 0.0, 0.0
        if self.phase == 'back':
            self.progress = 0.6 + 0.4 * min(1.0, el / self.DRIVE_S)
            if el >= self.DRIVE_S:
                return None
            return -self.CMD, 0.0
        return None


class GyroCalibrationTask(Task):
    name = 'calib_gyro'
    label = 'Calibrazione giroscopio'

    def __init__(self, imu, duration=3.0):
        super().__init__()
        self.imu = imu
        self.duration = duration

    def start(self, now):
        super().start(now)
        self.imu.start_collect('gyro')

    def step(self, now, dt):
        self.progress = min(1.0, (now - self.t0) / self.duration)
        if self.progress >= 1.0:
            self.result = self.imu.calibrate_gyro_from(self.imu.stop_collect())
            return None
        return 0.0, 0.0

    def cancel(self):
        self.imu.stop_collect()
