"""Calibrated orientation (yaw / pitch / roll) from an MPU-9250 or any driver with the same read().

Two Madgwick filters run side by side:
  * fused: gyro + accel + magnetometer (magnetometer only while its field strength is plausible)
  * gyro:  gyro + accel only (yaw drifts slowly but is immune to magnetic disturbances)
The heading used for mapping comes from one of them (config mapping.heading_source).
"""
import json
import logging
import math
import threading
import time

import numpy as np

from raspi_tank.config import imu as imu_conf, mapping as mapping_conf, project_path
from raspi_tank.sensors.ahrs import Madgwick, quat_from_accel_mag

log = logging.getLogger('IMU')

INIT_SAMPLES = 100           # ~1 s at 100 Hz, robot must be still at startup
STILL_GYRO_LIMIT = 0.03      # rad/s: above this the robot is not considered still
BIAS_TRACK_ALPHA = 0.002     # online gyro bias tracking while the motors are off


def _parse_axis_map(spec):
    idx = {'x': 0, 'y': 1, 'z': 2}
    out = []
    for s in spec:
        s = s.strip().lower()
        sign = -1.0 if s.startswith('-') else 1.0
        out.append((idx[s.lstrip('+-')], sign))
    if sorted(i for i, _ in out) != [0, 1, 2]:
        raise ValueError('imu.axis_map must use each of x, y, z once: %r' % (spec,))
    return out


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class IMU:
    def __init__(self, driver, conf=imu_conf, heading_source=None):
        self.driver = driver
        self.conf = conf
        self.heading_source = heading_source or mapping_conf.get('heading_source', 'auto')
        self.has_mag = bool(getattr(driver, 'has_mag', False))
        self.chip = getattr(driver, 'chip', 'unknown')
        self._axis = _parse_axis_map(conf.get('axis_map', ('x', 'y', 'z')))
        self._cal_path = project_path(conf.get('calibration_file', 'calibration/imu.json'))
        self.cal = self._load_calibration()

        beta = conf.get('madgwick_beta', 0.04)
        self.fused = Madgwick(beta)
        self.gyro_filter = Madgwick(beta)
        self._lock = threading.Lock()

        self.ready = False
        self._init_buf = []
        self._t_last = None
        self._collect = None
        self._collect_kind = None

        self.roll = self.pitch = self.yaw = 0.0       # degrees
        self.yaw_gyro = 0.0                            # degrees
        self.yaw_rate = 0.0                            # rad/s, CCW +
        self.temperature = None
        self.accel = (0.0, 0.0, 9.81)
        self.gyro = (0.0, 0.0, 0.0)
        self.mag = None
        self.mag_ok = False
        self.mag_norm = None
        self.heading_epoch = 0                         # changes when the heading jumps (re-init)
        self.samples = 0
        self.rate_hz = 0.0
        self._rate_t0 = time.monotonic()
        self._rate_n = 0

    # ------------------------------------------------------------------ calibration storage
    def _load_calibration(self):
        cal = {'gyro_bias': [0.0, 0.0, 0.0], 'mag_offset': [0.0, 0.0, 0.0],
               'mag_scale': [1.0, 1.0, 1.0], 'mag_norm': None, 'mag_calibrated': False}
        try:
            with open(self._cal_path) as f:
                cal.update(json.load(f))
            log.info('IMU calibration loaded from %s (mag calibrated: %s)', self._cal_path, cal['mag_calibrated'])
        except FileNotFoundError:
            log.info('No IMU calibration file yet (%s)', self._cal_path)
        except Exception as e:
            log.warning('Cannot read IMU calibration %s: %s', self._cal_path, e)
        return cal

    def _save_calibration(self):
        self._cal_path.parent.mkdir(parents=True, exist_ok=True)
        data = dict(self.cal, chip=self.chip, saved_at=time.strftime('%Y-%m-%d %H:%M:%S'))
        with open(self._cal_path, 'w') as f:
            json.dump(data, f, indent=2)
        log.info('IMU calibration saved to %s', self._cal_path)

    @property
    def mag_calibrated(self):
        return self.has_mag and bool(self.cal.get('mag_calibrated'))

    # ------------------------------------------------------------------ main update
    def _remap(self, v):
        return tuple(v[i] * s for i, s in self._axis)

    def _correct_mag(self, m):
        off, sc = self.cal['mag_offset'], self.cal['mag_scale']
        return ((m[0] - off[0]) * sc[0], (m[1] - off[1]) * sc[1], (m[2] - off[2]) * sc[2])

    def update(self, now=None, still=False, motors_on=False):
        """Read the sensor once and update the filters. Call at ~imu.rate_hz from one thread.

        still: motors off for a while (gyro bias tracking). motors_on: motor currents disturb
        the magnetometer, so with mag_only_when_stopped it only corrects the yaw when they are off.
        """
        now = time.monotonic() if now is None else now
        accel, gyro_raw, mag_raw, temp = self.driver.read()
        accel = self._remap(accel)
        gyro_raw = self._remap(gyro_raw)
        if mag_raw is not None:
            mag_raw = self._remap(mag_raw)
            self.mag = mag_raw
        mag_raw = self.mag if self.has_mag else None

        with self._lock:
            self.temperature = temp
            self.accel = accel
            if self._collect is not None:
                if self._collect_kind == 'gyro':
                    self._collect.append(gyro_raw)
                elif self._collect_kind == 'mag' and mag_raw is not None and not motors_on:
                    self._collect.append(mag_raw)

            if not self.ready:
                self._init_buf.append((accel, gyro_raw, mag_raw))
                if len(self._init_buf) >= INIT_SAMPLES:
                    self._finish_init()
                self._t_last = now
                return

            dt = now - self._t_last if self._t_last is not None else 0.01
            self._t_last = now
            dt = min(max(dt, 1e-4), 0.05)

            bias = self.cal['gyro_bias']
            gyro = (gyro_raw[0] - bias[0], gyro_raw[1] - bias[1], gyro_raw[2] - bias[2])
            if still and max(abs(g) for g in gyro) < STILL_GYRO_LIMIT:
                self.cal['gyro_bias'] = [b + BIAS_TRACK_ALPHA * (g - b) for b, g in zip(bias, gyro_raw)]
            self.gyro = gyro

            mag = None
            self.mag_ok = False
            if mag_raw is not None and self.mag_calibrated:
                mag = self._correct_mag(mag_raw)
                n = math.sqrt(sum(c * c for c in mag))
                self.mag_norm = n
                ref = self.cal.get('mag_norm') or n
                self.mag_ok = abs(n - ref) / ref < self.conf.get('mag_tolerance', 0.25)

            use_mag = self.mag_ok and not (motors_on and self.conf.get('mag_only_when_stopped', True))
            if use_mag:
                self.fused.update(gyro, accel, mag, dt)
            else:
                self.fused.update_imu(gyro, accel, dt)
            self.gyro_filter.update_imu(gyro, accel, dt)

            roll, pitch, yaw = self.fused.euler()
            self.roll, self.pitch, self.yaw = math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
            self.yaw_gyro = math.degrees(self.gyro_filter.euler()[2])
            self.yaw_rate = gyro[2]   # ground robot: body z is (nearly) vertical

            self.samples += 1
            self._rate_n += 1
            if now - self._rate_t0 >= 1.0:
                self.rate_hz = self._rate_n / (now - self._rate_t0)
                self._rate_t0, self._rate_n = now, 0

    def _finish_init(self):
        acc = np.mean([s[0] for s in self._init_buf], axis=0)
        gyr = np.array([s[1] for s in self._init_buf])
        mags = [s[2] for s in self._init_buf if s[2] is not None]
        if gyr.std(axis=0).max() < 0.01:
            self.cal['gyro_bias'] = gyr.mean(axis=0).tolist()
            log.info('Gyro bias measured at startup: %s deg/s',
                     ', '.join('%.3f' % math.degrees(b) for b in self.cal['gyro_bias']))
        else:
            log.warning('Robot moving during startup: using stored gyro bias')
        mag = None
        if mags and self.mag_calibrated:
            mag = self._correct_mag(tuple(np.mean(mags, axis=0)))
        q = quat_from_accel_mag(tuple(acc), mag)
        self.fused.reset(q)
        self.gyro_filter.reset(q)
        self._init_buf = []
        self.ready = True
        self.heading_epoch += 1
        log.info('IMU ready (%s, magnetometer %s)', self.chip,
                 'calibrated' if self.mag_calibrated else ('NOT calibrated' if self.has_mag else 'absent'))

    # ------------------------------------------------------------------ heading for navigation
    @property
    def heading_uses_mag(self):
        if self.heading_source == 'gyro':
            return False
        if self.heading_source == 'fused':
            return True
        return self.mag_calibrated

    def heading(self):
        """Yaw (radians, CCW +) of the source used for navigation, plus its epoch."""
        with self._lock:
            filt = self.fused if self.heading_uses_mag else self.gyro_filter
            return filt.euler()[2], self.heading_epoch

    # ------------------------------------------------------------------ calibration routines
    def start_collect(self, kind):
        with self._lock:
            self._collect = []
            self._collect_kind = kind

    def stop_collect(self):
        with self._lock:
            data, self._collect, self._collect_kind = self._collect or [], None, None
        return data

    def calibrate_gyro_from(self, samples):
        arr = np.array(samples)
        if len(arr) < 50:
            return {'ok': False, 'error': 'troppo pochi campioni'}
        if arr.std(axis=0).max() > 0.01:
            return {'ok': False, 'error': 'il robot si è mosso durante la calibrazione'}
        with self._lock:
            self.cal['gyro_bias'] = arr.mean(axis=0).tolist()
        self._save_calibration()
        return {'ok': True, 'bias_dps': [round(math.degrees(b), 3) for b in self.cal['gyro_bias']]}

    def calibrate_mag_from(self, samples):
        """Hard/soft-iron calibration from samples taken while turning (min/max per axis)."""
        arr = np.array(samples)
        if len(arr) < 150:
            return {'ok': False, 'error': 'troppo pochi campioni magnetometro (%d)' % len(arr)}
        lo = np.percentile(arr, 1, axis=0)
        hi = np.percentile(arr, 99, axis=0)
        span = hi - lo
        if max(span[0], span[1]) < 10.0:
            return {'ok': False, 'error': 'rotazione insufficiente (escursione %.1f uT)' % max(span[0], span[1])}
        offset = list(self.cal['mag_offset'])
        scale = [1.0, 1.0, 1.0]
        covered = [i for i in range(3) if span[i] > 0.35 * span.max()]
        mean_span = float(np.mean(span[covered]))
        for i in covered:
            offset[i] = float((hi[i] + lo[i]) / 2)
            scale[i] = float(mean_span / span[i])
        corrected = (arr - np.array(offset)) * np.array(scale)
        norm = float(np.median(np.linalg.norm(corrected, axis=1)))
        with self._lock:
            self.cal.update(mag_offset=offset, mag_scale=scale, mag_norm=norm, mag_calibrated=True)
            # restart the fused filter from the now-meaningful magnetometer
            mag = self._correct_mag(self.mag) if self.mag is not None else None
            self.fused.reset(quat_from_accel_mag(self.accel, mag))
            self.heading_epoch += 1
        self._save_calibration()
        return {'ok': True, 'offset_ut': [round(v, 2) for v in offset],
                'scale': [round(v, 3) for v in scale], 'field_ut': round(norm, 1),
                'axes_calibrated': ''.join('xyz'[i] for i in covered), 'samples': len(arr)}

    # ------------------------------------------------------------------ telemetry
    def snapshot(self):
        with self._lock:
            return {
                'ready': self.ready,
                'chip': self.chip,
                'yaw': round(self.yaw, 1),
                'yaw_gyro': round(self.yaw_gyro, 1),
                'pitch': round(self.pitch, 1),
                'roll': round(self.roll, 1),
                'yaw_rate_dps': round(math.degrees(self.yaw_rate), 1),
                'temp': round(self.temperature, 1) if self.temperature is not None else None,
                'has_mag': self.has_mag,
                'mag_calibrated': self.mag_calibrated,
                'mag_ok': self.mag_ok,
                'mag_ut': round(self.mag_norm, 1) if self.mag_norm is not None else None,
                'heading_source': 'fused' if self.heading_uses_mag else 'gyro',
                'rate_hz': round(self.rate_hz),
            }

    def close(self):
        close = getattr(self.driver, 'close', None)
        if close:
            close()


class NullIMUDriver:
    """Used when no IMU answers: level, motionless, no magnetometer."""
    chip = 'assente'
    has_mag = False

    def read(self):
        return (0.0, 0.0, 9.81), (0.0, 0.0, 0.0), None, None
