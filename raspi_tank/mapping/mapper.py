"""Mapper: turns laser readings + pose into the occupancy grid (in its own thread)."""
import logging
import math
import queue
import time

from raspi_tank.config import lasers as lasers_conf, mapping as mapping_conf, project_path
from raspi_tank.mapping.grid import OccupancyGrid

log = logging.getLogger('Mapper')


class Mapper:
    def __init__(self, pose, imu, grid=None, conf=mapping_conf, lasers=lasers_conf):
        self.pose = pose
        self.imu = imu
        self.conf = conf
        self.grid = grid or OccupancyGrid(conf['size_m'], conf['resolution_m'], conf['l_occ'],
                                          conf['l_free'], conf['l_min'], conf['l_max'])
        self.mounts = {k: (v[0], v[1], math.radians(v[2])) for k, v in lasers['mounts'].items()}
        self.fov = math.radians(lasers['fov_deg'])
        self.min_range = lasers['min_range_m']
        self.max_range = lasers['max_range_m']
        # a VL53L1X measurement is integrated over the timing budget and seen up to one poll later
        self.latency = lasers['timing_budget_ms'] / 2000.0 + 0.01
        self.enabled = True
        self.dropped = 0
        self.beams = 0
        self._q = queue.Queue(maxsize=1000)
        self._stopped = False
        self._last_disc = None

    def on_sensor(self, kind, t, data):
        """Hub listener (sensor thread): snapshot the pose now, integrate later."""
        if kind != 'laser' or not self.enabled:
            return
        name, r = data
        if name not in self.mounts or r is None:
            return
        x, y, th = self.pose.get()
        th -= self.imu.yaw_rate * self.latency
        tilted = max(abs(self.imu.pitch), abs(self.imu.roll)) > self.conf['max_tilt_deg']
        try:
            self._q.put_nowait((x, y, th, name, r, tilted))
        except queue.Full:
            self.dropped += 1

    def run(self):
        log.info('Mapper started')
        while not self._stopped:
            try:
                x, y, th, name, r, tilted = self._q.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                self._integrate(x, y, th, name, r, tilted)
            except Exception:
                log.exception('Mapping error')

    def _integrate(self, x, y, th, name, r, tilted):
        if tilted or r < self.min_range or r > self.max_range:
            return
        mx, my, ma = self.mounts[name]
        c, s = math.cos(th), math.sin(th)
        sx, sy = x + mx * c - my * s, y + mx * s + my * c
        self.grid.integrate_beam(sx, sy, th + ma, r, hit=True, fov=self.fov)
        self.beams += 1
        if self._last_disc is None or (x - self._last_disc[0]) ** 2 + (y - self._last_disc[1]) ** 2 > 0.0025:
            self.grid.free_disc(x, y, 0.08)
            self._last_disc = (x, y)

    def reset(self):
        self.grid.reset()
        self.pose.reset()
        self._last_disc = None
        while not self._q.empty():
            try:
                self._q.get_nowait()
            except queue.Empty:
                break

    def save(self):
        d = project_path(self.conf.get('maps_dir', 'maps'))
        d.mkdir(parents=True, exist_ok=True)
        base = d / time.strftime('map_%Y%m%d_%H%M%S')
        trail = self.pose.trail_points(max_points=100000)
        self.grid.save_npz(str(base) + '.npz', trail=trail)
        png, _ = self.grid.png(opaque=True, scale=2)
        if png:
            with open(str(base) + '.png', 'wb') as f:
                f.write(png)
        log.info('Map saved to %s.{npz,png}', base)
        return base.name

    def stop(self):
        self._stopped = True
