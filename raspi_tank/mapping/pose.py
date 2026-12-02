"""2-D pose (x, y, theta) of the robot without wheel encoders.

* heading: from the IMU (unwrapped, relative to the start)
* distance: commanded track speed x speed_scale (m/s at 100%), integrated at the IMU rate
* correction: while the heading does not change, the change of the front laser range is the
  distance actually travelled, whatever the angle of the wall. A Kalman filter on that range
  weighs model and laser (a near wall counts a lot, a far one little), rejects outliers
  (a person walking by) and keeps working while stopping (it catches the coasting).
* speed: the same filter also estimates the error of speed_scale (a second state, correlated
  with the range), but only in front of a surface the map shows perpendicular to the beam.
  A calibrated speed is trusted and moves little; an unknown one is learned in a few dm.
"""
import json
import logging
import math
import threading
import time

from raspi_tank.config import drive as drive_conf, lasers as lasers_conf, project_path

log = logging.getLogger('Pose')


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class PoseEstimator:
    MAX_TRAIL = 20000

    MAX_INCIDENCE_DEG = 30.0      # oblique surfaces bias the range change of a wide cone
    LEARN_MAX_INCIDENCE_DEG = 20.0
    SPEED_SD_UNKNOWN = 0.30       # relative uncertainty of a speed never measured
    SPEED_SD_LOADED = 0.05        # ... of the speed learned in a previous run (battery, floor)
    SPEED_SD_CALIBRATED = 0.02    # ... right after the calibration
    SPEED_DRIFT = 0.01            # growth of the relative uncertainty per sqrt(metre)
    SLIP_SD = 0.05                # travel error per step not explained by the speed (slip, motor lag)

    def __init__(self, imu, drive, max_speed_mps=None, max_range_m=None, front_offset_m=None):
        self.imu = imu
        self.drive = drive
        # incidence_fn(x, y, beam_angle) -> degrees or None, set by Robot to OccupancyGrid.incidence
        self.incidence_fn = None
        self.front_offset = front_offset_m if front_offset_m is not None else lasers_conf['mounts']['front'][0]
        self.speed_scale = max_speed_mps or drive_conf['max_speed_mps']
        self._scale0 = self.speed_scale
        self.speed_file = None          # set by Robot: the learned speed survives restarts
        self._saved_scale = None
        self._saved_t = 0.0
        self.max_range = max_range_m or lasers_conf['max_range_m']
        self._speed_var = self.SPEED_SD_UNKNOWN ** 2
        self._lock = threading.Lock()
        self.reset()

    def reset(self, x=0.0, y=0.0, theta=0.0):
        with self._lock:
            self.x, self.y, self.theta = x, y, theta
            self._yaw_prev = None
            self._epoch = None
            self._t_prev = None
            self._s_model = 0.0
            self._kf = None
            self.odometer = 0.0
            self.laser_corrected = 0.0
            self.trail = [(x, y)]

    def place(self, x, y, theta, trail=None):
        """Put the robot at a pose of the map (session restored, or set by hand from the GUI)."""
        with self._lock:
            self.x, self.y, self.theta = float(x), float(y), float(theta)
            self._kf = None
            self._s_model = 0.0
            self.trail = [tuple(p) for p in trail] if trail else [(self.x, self.y)]

    def on_sensor(self, kind, t, data):
        if kind == 'imu':
            self._on_imu(t)
        elif kind == 'laser' and data[0] == 'front':
            self._on_front(t, data[1])

    def _on_imu(self, t):
        if not self.imu.ready:
            self._t_prev = t
            return
        yaw, epoch = self.imu.heading()
        lin = self.drive.linear()
        with self._lock:
            if self._yaw_prev is None or epoch != self._epoch:
                self._yaw_prev, self._epoch = yaw, epoch      # heading source re-initialised: no jump
            dtheta = _wrap(yaw - self._yaw_prev)
            self._yaw_prev = yaw
            self.theta += dtheta
            dt = 0.0 if self._t_prev is None else min(max(t - self._t_prev, 0.0), 0.1)
            self._t_prev = t
            ds = lin * self.speed_scale * dt
            if ds:
                mid = self.theta - dtheta / 2
                self.x += ds * math.cos(mid)
                self.y += ds * math.sin(mid)
                self._s_model += ds
                self.odometer += abs(ds)
                lx, ly = self.trail[-1]
                if (self.x - lx) ** 2 + (self.y - ly) ** 2 > 0.0025:
                    self.trail.append((self.x, self.y))
                    if len(self.trail) > self.MAX_TRAIL:
                        self.trail = self.trail[::2]

    @staticmethod
    def range_sigma(r):
        """VL53L1X noise (1 sigma, m) as a function of range."""
        return 0.005 + 0.01 * r

    def _on_front(self, t, r):
        """1-D Kalman filter on the range w to the surface in front of the robot.

        Prediction: w decreases by the model distance s_model. Update: the laser reading.
        The correction -K*nu moves the robot along its heading. The chain restarts when the
        heading changes or when readings stay inconsistent (another surface came into view).
        """
        if r is None:
            return      # dropout: keep predicting with the model, bridge the gap
        with self._lock:
            k = self._kf
            usable = (k is not None
                      and t - k['t'] < 0.35
                      and abs(self.theta - k['theta0']) < math.radians(1.5)   # heading held since chain start
                      and max(r, k['r']) < self.max_range * 0.95)
            inc = None
            if usable and self.incidence_fn is not None:
                d = self.front_offset + r
                inc = self.incidence_fn(self.x + d * math.cos(self.theta), self.y + d * math.sin(self.theta), self.theta)
                usable = inc is None or inc < self.MAX_INCIDENCE_DEG
            if not usable:
                self._kf_start(r, t)
                return
            s_model = self._s_model
            # prediction: the range shrinks by the model distance; its uncertainty grows with
            # the uncertainty of the speed factor c (state 2, correlated with the range)
            pcc = k['pcc']
            pww = k['pww'] - 2.0 * s_model * k['pwc'] + s_model * s_model * pcc + (self.SLIP_SD * s_model) ** 2 + 0.002 ** 2
            pwc = k['pwc'] - s_model * pcc
            pcc = min(pcc + self.SPEED_DRIFT ** 2 * abs(s_model), self.SPEED_SD_UNKNOWN ** 2)
            w_pred = k['w'] - s_model
            meas_var = self.range_sigma(r) ** 2
            nu = r - w_pred
            S = pww + meas_var
            if nu * nu > 9.0 * S and abs(nu) > 0.02:
                k['rejects'] += 1
                if k['rejects'] >= 3:
                    self._kf_start(r, t)
                return
            kw = pww / S
            # The laser refines the model but cannot overrule it: a cone grazing a surface parallel
            # to the motion makes the range shrink much faster than the robot moves.
            # (when the motors have just stopped, allow a few mm per reading: the robot coasts)
            limit = 0.25 * abs(s_model) if abs(s_model) > 0.002 else 0.003
            corr = max(-limit, min(limit, -kw * nu))
            self.x += corr * math.cos(self.theta)
            self.y += corr * math.sin(self.theta)
            self.odometer += abs(s_model + corr) - abs(s_model)
            if abs(s_model) > 1e-4:
                self.laser_corrected += abs(s_model + corr)
            # Speed: only in front of a surface the map confirms is roughly perpendicular to the beam
            if inc is not None and inc < self.LEARN_MAX_INCIDENCE_DEG and abs(s_model) > 1e-4:
                kc = pwc / S
                c = max(0.8, min(1.25, 1.0 + kc * nu))
                self.speed_scale = max(0.25 * self._scale0, min(4.0 * self._scale0, self.speed_scale * c))
                pww, pwc, pcc = pww - kw * kw * S, pwc - kw * kc * S, max(pcc - kc * kc * S, 1e-6)
                self._maybe_save()
            else:
                pww, pwc = (1.0 - kw) * pww, 0.0
            self._speed_var = pcc
            k.update(w=w_pred + kw * nu, pww=pww, pwc=pwc, pcc=pcc, r=r, t=t, rejects=0)
            self._s_model = 0.0

    def _kf_start(self, r, t):
        """(Re)start the range filter from this reading (lock held)."""
        self._kf = {'w': r, 'pww': self.range_sigma(r) ** 2, 'pwc': 0.0, 'pcc': self._speed_var,
                    'r': r, 't': t, 'theta0': self.theta, 'rejects': 0}
        self._s_model = 0.0

    # ------------------------------------------------------------------ learned speed persistence
    def load_speed(self, path):
        self.speed_file = project_path(path)
        try:
            with open(self.speed_file) as f:
                v = float(json.load(f)['speed_mps'])
            if 0.25 * self._scale0 <= v <= 4.0 * self._scale0:
                self.speed_scale = self._saved_scale = v
                self._speed_var = self.SPEED_SD_LOADED ** 2
                log.info('Learned track speed loaded: %.3f m/s', v)
        except FileNotFoundError:
            pass
        except Exception as e:
            log.warning('Cannot read %s: %s', self.speed_file, e)

    def set_speed(self, v):
        with self._lock:
            self.speed_scale = max(0.25 * self._scale0, min(4.0 * self._scale0, v))
            self._speed_var = self.SPEED_SD_CALIBRATED ** 2
            if self._kf is not None:
                self._kf.update(pwc=0.0, pcc=self._speed_var)
        self._maybe_save(force=True)

    def _maybe_save(self, force=False):
        if self.speed_file is None:
            return
        now = time.monotonic()
        old = self._saved_scale
        if not force and (now - self._saved_t < 30 or (old and abs(self.speed_scale / old - 1) < 0.03)):
            return
        self._saved_scale, self._saved_t = self.speed_scale, now
        data = {'speed_mps': round(self.speed_scale, 4), 'saved_at': time.strftime('%Y-%m-%d %H:%M:%S')}

        def write():
            try:
                self.speed_file.parent.mkdir(parents=True, exist_ok=True)
                with open(self.speed_file, 'w') as f:
                    json.dump(data, f)
            except Exception as e:
                log.warning('Cannot save %s: %s', self.speed_file, e)
        threading.Thread(target=write, daemon=True).start()

    def get(self):
        with self._lock:
            return self.x, self.y, self.theta

    def speed_uncertainty(self):
        """Relative uncertainty (1 sigma) of the track speed used for the distance."""
        return math.sqrt(self._speed_var)

    def snapshot(self):
        with self._lock:
            return {
                'x': round(self.x, 3), 'y': round(self.y, 3),
                'th': round(math.degrees(self.theta), 1),
                'odo': round(self.odometer, 2),
                'laser_pct': round(100 * self.laser_corrected / self.odometer) if self.odometer > 0.05 else 0,
                'speed_mps': round(self.speed_scale, 3),
                'speed_sd_pct': round(100 * math.sqrt(self._speed_var), 1),
            }

    def trail_points(self, max_points=1500):
        with self._lock:
            pts = list(self.trail)
        step = max(1, len(pts) // max_points)
        pts = pts[::step] + ([pts[-1]] if step > 1 else [])
        return [v for p in pts for v in (round(p[0], 3), round(p[1], 3))]
