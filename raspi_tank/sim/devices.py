"""Simulated tank: ground-truth body plus motor, lasers, IMU and camera with the real interfaces."""
import logging
import math
import random
import threading
import time

import cv2
import numpy as np

from raspi_tank.config import camera as camera_conf, sim as sim_conf
from raspi_tank.sim import world as W

log = logging.getLogger('Sim')


class SimBody:
    TRACK_WIDTH = 0.15
    RADIUS = 0.12

    def __init__(self, world, start=W.START_POSE, conf=sim_conf):
        self.world = world
        self.start = start
        self.x, self.y, self.theta = start
        self.vmax = conf['true_max_speed_mps']
        self.asym = conf['track_asymmetry']
        self.left = self.right = 0.0
        self.v = self.omega = 0.0
        self.accel_fwd = 0.0
        self._lock = threading.Lock()
        self._stopped = False

    def set_tracks(self, left, right):
        with self._lock:
            self.left, self.right = left, right

    def run(self):
        last = time.monotonic()
        while not self._stopped:
            time.sleep(0.005)
            now = time.monotonic()
            self.step(now - last)
            last = now

    def step(self, dt):
        with self._lock:
            vl = self.left * self.vmax * (1 - self.asym / 2)
            vr = self.right * self.vmax * (1 + self.asym / 2)
            v_target = (vl + vr) / 2
            w_target = (vr - vl) / self.TRACK_WIDTH * 0.85      # skid-steer loses some rotation
            k = min(1.0, dt / 0.08)                             # motor/track inertia
            v_prev = self.v
            self.v += (v_target - self.v) * k
            self.omega += (w_target - self.omega) * k
            self.accel_fwd = (self.v - v_prev) / dt if dt > 0 else 0.0
            th = self.theta + self.omega * dt
            nx = self.x + self.v * dt * math.cos(th)
            ny = self.y + self.v * dt * math.sin(th)
            if self.world.clearance(nx, ny) > self.RADIUS:
                self.x, self.y = nx, ny
            else:
                self.v = 0.0                                    # bumped into something
            self.theta = th

    def pose(self):
        with self._lock:
            return self.x, self.y, self.theta

    def place(self, x, y, theta, start=None):
        """Restore a saved simulation (the world persists across restarts like the real house)."""
        with self._lock:
            self.x, self.y, self.theta = x, y, theta
            if start is not None:
                self.start = tuple(start)

    def rebase(self):
        """The map was reset: the robot's current pose becomes the map origin."""
        with self._lock:
            self.start = (self.x, self.y, self.theta)

    def truth_in_map(self):
        """Ground truth expressed in the map frame (the robot starts at 0,0 facing +x)."""
        x, y, th = self.pose()
        sx, sy, sth = self.start
        c, s = math.cos(-sth), math.sin(-sth)
        dx, dy = x - sx, y - sy
        return dx * c - dy * s, dx * s + dy * c, th - sth

    def stop(self):
        self._stopped = True


class SimMotor:
    def __init__(self, body):
        self.body = body
        self.left = self.right = 0.0

    def drive(self, left, right):
        self.left, self.right = left, right
        self.body.set_tracks(left, right)

    def stop(self):
        self.drive(0.0, 0.0)

    def cleanup(self):
        self.stop()


class SimLaser:
    def __init__(self, body, name, mount, rate_hz=20, fov_deg=20.0, max_range=3.8):
        self.body = body
        self.name = name
        self.mx, self.my, self.ma = mount[0], mount[1], math.radians(mount[2])
        self.period = 1.0 / rate_hz
        self.fov = math.radians(fov_deg)
        self.max_range = max_range
        self.distance = None
        self.timestamp = None
        self._next = time.monotonic()
        self.ok = True

    @property
    def range_m(self):
        return self.distance / 100.0 if self.distance is not None else None

    def poll(self):
        now = time.monotonic()
        if now < self._next:
            return False
        self._next = now + self.period
        x, y, th = self.body.pose()
        c, s = math.cos(th), math.sin(th)
        sx, sy = x + self.mx * c - self.my * s, y + self.mx * s + self.my * c
        angles = th + self.ma + np.linspace(-self.fov / 2, self.fov / 2, 7)
        d, _, _ = self.body.world.raycast(sx, sy, angles, max_range=10.0)
        # the sensor reports the dominant target: the central rays weigh more than the edges
        r = float(min(d[3], np.percentile(d, 25) * 1.02))
        if r > self.max_range or random.random() < 0.02:
            self.distance = None
        else:
            r += random.gauss(0, 0.004 + 0.008 * r)
            self.distance = round(r * 100, 1)
        self.timestamp = now
        return True

    def getMeasurement(self):
        self.poll()
        return self.distance

    def stop(self):
        pass


class SimIMUDriver:
    chip = 'MPU-9250 (simulato)'
    has_mag = True

    def __init__(self, body, conf=sim_conf):
        self.body = body
        self.bias = [math.radians(b) for b in conf['gyro_bias_dps']]
        self.hard_iron = conf['mag_hard_iron_ut']
        self._mag_next = 0.0
        self._mag = None

    def read(self):
        b = self.body
        with b._lock:
            th, v, w, a_fwd = b.theta, b.v, b.omega, b.accel_fwd
            load = (abs(b.left) + abs(b.right)) / 2
            x, y = b.x, b.y
        g = random.gauss
        accel = (a_fwd + g(0, 0.05), v * w + g(0, 0.05), 9.80665 + g(0, 0.05))
        gyro = (self.bias[0] + g(0, 0.003), self.bias[1] + g(0, 0.003), w + self.bias[2] + g(0, 0.003))
        mag = None
        now = time.monotonic()
        if now >= self._mag_next:                    # AK8963 runs at 100 Hz
            self._mag_next = now + 0.01
            psi = math.radians(W.MAG_NORTH_DEG) - th
            mx, my, mz = W.MAG_H_UT * math.cos(psi), W.MAG_H_UT * math.sin(psi), W.MAG_V_UT
            # motor currents and a fridge disturb the field
            mx += 5.0 * load
            my -= 3.0 * load
            dfx, dfy = x - W.FRIDGE[0], y - W.FRIDGE[1]
            dist = max(0.3, math.hypot(dfx, dfy))
            fridge = 60.0 * (0.5 / dist) ** 3
            mx += fridge
            mz += fridge
            hx, hy, hz = self.hard_iron
            mag = (mx + hx + g(0, 0.4), my + hy + g(0, 0.4), mz + hz + g(0, 0.4))
        return accel, gyro, mag, 31.5 + g(0, 0.05)


class SimCameraSource:
    """First-person view rendered by ray casting the world (camera 12 cm above the floor)."""
    W, H = 320, 240
    FOV = math.radians(62)
    CAM_H = 0.12

    def __init__(self, body, fps=None):
        self.body = body
        self.period = 1.0 / (fps or sim_conf['camera_fps'])
        self._next = time.monotonic()
        self.f = (self.W / 2) / math.tan(self.FOV / 2)
        cols = np.arange(self.W) + 0.5
        self.col_off = np.arctan((self.W / 2 - cols) / self.f)     # left of the image = CCW
        self.rows = np.arange(self.H)[:, None].astype(np.float64)
        world = body.world
        self.is_wall = world.height >= 2.0
        self.out_size = tuple(camera_conf['resolution'])

    def read(self):
        delay = self._next - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        self._next = time.monotonic() + self.period
        x, y, th = self.body.pose()
        return cv2.resize(self.render(x, y, th), self.out_size, interpolation=cv2.INTER_LINEAR)

    def _layer(self, x, y, th, mask):
        world = self.body.world
        angles = th + self.col_off
        d, idx, along = world.raycast(x, y, angles, max_range=30.0, mask=mask)
        perp = np.maximum(d * np.cos(self.col_off), 0.05)
        hgt = world.height[idx]
        hz = self.H / 2
        top = hz - self.f * (hgt - self.CAM_H) / perp
        bot = hz + self.f * self.CAM_H / perp
        shade = np.clip(1.25 / (1 + 0.22 * perp), 0.25, 1.0)
        color = world.color[idx] * shade[:, None]
        stripe = (np.mod(along, 0.6) < 0.025)
        color[stripe] *= 0.75
        hit = np.isfinite(d) & (d < 30.0)
        return perp, top, bot, color, hit

    def render(self, x, y, th):
        H, Wd = self.H, self.W
        img = np.empty((H, Wd, 3), np.float64)
        hz = H / 2
        # ceiling gradient
        img[:] = np.linspace(70, 40, H)[:, None, None] * np.array([1.0, 0.95, 0.9])
        # floor casting: wooden parquet with distance fog
        rows = self.rows[int(hz) + 1:]
        dist = self.f * self.CAM_H / (rows - hz + 0.5)
        ray = dist / np.cos(self.col_off)[None, :]
        ang = th + self.col_off[None, :]
        fx, fy = x + ray * np.cos(ang), y + ray * np.sin(ang)
        board = (np.floor(fx / 0.9) + np.floor(fy / 0.15)).astype(np.int64) & 1
        base = np.where(board[..., None] == 1, [60, 100, 140], [50, 86, 122]).astype(np.float64)
        fog = np.clip(1.4 / (1 + 0.35 * dist), 0.15, 1.0)
        img[int(hz) + 1:] = base * fog[..., None]
        # walls, then furniture in front of them
        pw, tw, bw, cw, hw = self._layer(x, y, th, self.is_wall)
        m = (self.rows >= tw[None, :]) & (self.rows < bw[None, :]) & hw[None, :]
        img = np.where(m[..., None], cw[None, :, :], img)
        if (~self.is_wall).any():
            pf, tf, bf, cf, hf = self._layer(x, y, th, ~self.is_wall)
            front = hf & (pf < pw)
            m = (self.rows >= tf[None, :]) & (self.rows < bf[None, :]) & front[None, :]
            img = np.where(m[..., None], cf[None, :, :], img)
        out = np.clip(img, 0, 255).astype(np.uint8)
        cv2.putText(out, 'SIM', (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 220, 230), 1, cv2.LINE_AA)
        return out

    def close(self):
        pass
