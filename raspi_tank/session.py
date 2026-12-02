"""Session: the map, the robot's position and its trail survive restarts (a deploy restarts the
server). Saved every few seconds when something changed, and on shutdown.

On start the robot is assumed to be where it was left. If it was moved while off, the GUI's
"Riposiziona" puts it back on the map.
"""
import logging
import os
import threading
import time

import numpy as np

from raspi_tank.config import project_path

log = logging.getLogger('Session')


class Session:
    def __init__(self, path, grid, pose, body=None, interval_s=30.0):
        self.path = project_path(path)
        self.grid = grid
        self.pose = pose
        self.body = body
        self.interval = interval_s
        self.info = None
        self._last = None
        self._io = threading.Lock()
        self._stopped = threading.Event()

    def _signature(self):
        x, y, th = self.pose.get()
        return self.grid.version, round(x, 2), round(y, 2), round(th, 2)

    def restore(self):
        """Load the last session. Returns info for the GUI, or None if there was none."""
        try:
            data = self.grid.load_npz(self.path)
            x, y, th = (float(v) for v in data['pose'])
            trail = data['trail'].reshape(-1, 2).tolist() if 'trail' in data else None
            self.pose.place(x, y, th, trail=trail)
            if self.body is not None and 'sim_body' in data:
                b = [float(v) for v in data['sim_body']]
                self.body.place(b[0], b[1], b[2], start=b[3:6])
            saved_at = float(data['saved_at'])
        except FileNotFoundError:
            return None
        except Exception as e:
            log.warning('Cannot restore %s: %s', self.path, e)
            self.grid.reset()
            return None
        self._last = self._signature()
        self.info = {'restored': True, 'saved_at': time.strftime('%d/%m %H:%M', time.localtime(saved_at))}
        log.info('Session restored (saved %s): robot at (%.2f, %.2f)', self.info['saved_at'], x, y)
        return self.info

    def save(self, force=False):
        sig = self._signature()
        if not force and sig == self._last:
            return False
        with self._io:
            x, y, th = self.pose.get()
            extra = {'pose': np.array([x, y, th]), 'saved_at': time.time(),
                     'trail': np.array(self.pose.trail_points(max_points=20000), np.float32)}
            if self.body is not None:
                extra['sim_body'] = np.array(list(self.body.pose()) + list(self.body.start))
            self.path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.path.with_name(self.path.stem + '.tmp.npz')
            self.grid.save_npz(str(tmp), **extra)
            os.replace(tmp, self.path)
        self._last = sig
        return True

    def run(self):
        while not self._stopped.wait(self.interval):
            try:
                self.save()
            except Exception:
                log.exception('Autosave failed')

    def stop(self):
        self._stopped.set()
        try:
            self.save()
        except Exception:
            log.exception('Final save failed')
