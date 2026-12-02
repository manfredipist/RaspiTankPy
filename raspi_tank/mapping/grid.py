"""Log-odds occupancy grid built from range beams (VL53L1X cones or any lidar ray)."""
import threading

import cv2
import numpy as np

# Map colours (BGR) used for the PNG sent to the GUI and for saved maps
FREE_BGR = (56, 42, 29)          # #1d2a38
OCCUPIED_BGR = (200, 216, 63)    # #3fd8c8
BACKGROUND_BGR = (20, 15, 11)    # #0b0f14


class OccupancyGrid:
    def __init__(self, size_m=30.0, resolution=0.05, l_occ=0.85, l_free=-0.4, l_min=-4.0, l_max=4.0):
        self.res = resolution
        self.n = int(round(size_m / resolution))
        self.origin = -self.n * resolution / 2.0     # world coordinate of the edge of cell 0
        self.l_occ, self.l_free, self.l_min, self.l_max = l_occ, l_free, l_min, l_max
        self._lock = threading.Lock()
        self.reset()

    def reset(self):
        with self._lock:
            self.L = np.zeros((self.n, self.n), np.float32)    # indexed [iy, ix]
            self.bbox = None                                   # [ix0, iy0, ix1, iy1] inclusive
            self.version = 0

    # ------------------------------------------------------------------ geometry
    def _indices(self, xs, ys):
        ix = np.floor((xs - self.origin) / self.res).astype(np.int64)
        iy = np.floor((ys - self.origin) / self.res).astype(np.int64)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        return ix[ok], iy[ok]

    def _touch(self, ix, iy):
        if len(ix) == 0:
            return
        box = [int(ix.min()), int(iy.min()), int(ix.max()), int(iy.max())]
        if self.bbox is None:
            self.bbox = box
        else:
            b = self.bbox
            self.bbox = [min(b[0], box[0]), min(b[1], box[1]), max(b[2], box[2]), max(b[3], box[3])]

    def integrate_beam(self, x0, y0, angle, r, hit=True, fov=0.0, n_sub=5):
        """Free space along the cone up to r, occupied cell at the end of the central ray.

        The outer rays of the cone are shortened (up to 15%) because an oblique wall is
        closer at one edge of the cone than along its axis.
        """
        res = self.res
        half = fov / 2.0
        offsets = np.linspace(-half, half, n_sub) if fov > 0 and n_sub > 1 else np.zeros(1)
        xs, ys = [], []
        for d in offsets:
            reach = r * (1.0 - 0.15 * abs(d) / half) if half > 0 else r
            if hit:
                reach -= res
            if reach <= 0:
                continue
            t = np.arange(0.0, reach, res * 0.5)
            a = angle + d
            xs.append(x0 + t * np.cos(a))
            ys.append(y0 + t * np.sin(a))
        with self._lock:
            if xs:
                ix, iy = self._indices(np.concatenate(xs), np.concatenate(ys))
                flat = np.unique(iy * self.n + ix)
                if hit:
                    hx, hy = self._indices(np.array([x0 + r * np.cos(angle)]), np.array([y0 + r * np.sin(angle)]))
                    if len(hx):
                        flat = flat[flat != hy[0] * self.n + hx[0]]
                Lf = self.L.reshape(-1)
                Lf[flat] = np.maximum(Lf[flat] + self.l_free, self.l_min)
                self._touch(flat % self.n, flat // self.n)
            if hit:
                hx, hy = self._indices(np.array([x0 + r * np.cos(angle)]), np.array([y0 + r * np.sin(angle)]))
                if len(hx):
                    self.L[hy[0], hx[0]] = min(self.L[hy[0], hx[0]] + self.l_occ, self.l_max)
                    self._touch(hx, hy)
            self.version += 1

    def free_disc(self, x, y, radius):
        """The robot's own footprint is free space."""
        k = int(np.ceil(radius / self.res))
        cx, cy = self._indices(np.array([x]), np.array([y]))
        if not len(cx):
            return
        cx, cy = int(cx[0]), int(cy[0])
        with self._lock:
            ys, xs = np.mgrid[max(0, cy - k):min(self.n, cy + k + 1), max(0, cx - k):min(self.n, cx + k + 1)]
            mask = (xs - cx) ** 2 + (ys - cy) ** 2 <= k * k
            ys, xs = ys[mask], xs[mask]
            self.L[ys, xs] = np.maximum(self.L[ys, xs] + self.l_free, self.l_min)
            self._touch(xs, ys)
            self.version += 1

    # ------------------------------------------------------------------ queries / export
    def incidence(self, x, y, beam_angle, radius=0.2):
        """Angle (deg) between a beam and the normal of the mapped surface near (x, y).

        None when the map does not show a straight surface there (unknown, corner, clutter).
        """
        k = int(radius / self.res)
        cx, cy = self._indices(np.array([x]), np.array([y]))
        if not len(cx):
            return None
        cx, cy = int(cx[0]), int(cy[0])
        x0, y0 = max(0, cx - k), max(0, cy - k)
        with self._lock:
            win = self.L[y0:cy + k + 1, x0:cx + k + 1] > 0.4
        ys, xs = np.nonzero(win)
        if len(xs) < 5:
            return None
        pts = np.stack([xs, ys], axis=1).astype(np.float64)
        pts -= pts.mean(axis=0)
        evals, evecs = np.linalg.eigh(pts.T @ pts)
        if evals[1] < 4.0 * max(evals[0], 1e-9):
            return None
        tx, ty = evecs[:, 1]
        cosang = abs(-ty * np.cos(beam_angle) + tx * np.sin(beam_angle))
        return float(np.degrees(np.arccos(min(1.0, cosang))))

    def stats(self):
        with self._lock:
            free = int(np.count_nonzero(self.L < -0.4))
            occ = int(np.count_nonzero(self.L > 0.4))
        return {'free_m2': round(free * self.res ** 2, 2), 'occupied_cells': occ}

    def explored_bounds(self):
        """(xmin, ymin, xmax, ymax) of the explored area in world coordinates, or None."""
        with self._lock:
            if self.bbox is None:
                return None
            ix0, iy0, ix1, iy1 = self.bbox
        o, r = self.origin, self.res
        return o + ix0 * r, o + iy0 * r, o + (ix1 + 1) * r, o + (iy1 + 1) * r

    def region(self, xmin, ymin, xmax, ymax):
        """(log-odds copy, x0, y0) of the cells covering a world rectangle, clipped to the map."""
        r = self.res
        ix0 = max(0, int(np.floor((xmin - self.origin) / r)))
        iy0 = max(0, int(np.floor((ymin - self.origin) / r)))
        ix1 = min(self.n, int(np.ceil((xmax - self.origin) / r)))
        iy1 = min(self.n, int(np.ceil((ymax - self.origin) / r)))
        with self._lock:
            sub = self.L[iy0:max(iy0, iy1), ix0:max(ix0, ix1)].copy()
        return sub, self.origin + ix0 * r, self.origin + iy0 * r

    def crop(self, margin_m=1.0):
        """(log-odds crop, x0, y0) around the explored area, or None if empty."""
        with self._lock:
            if self.bbox is None:
                return None
            m = int(margin_m / self.res)
            ix0, iy0 = max(0, self.bbox[0] - m), max(0, self.bbox[1] - m)
            ix1, iy1 = min(self.n, self.bbox[2] + m + 1), min(self.n, self.bbox[3] + m + 1)
            sub = self.L[iy0:iy1, ix0:ix1].copy()
        return sub, self.origin + ix0 * self.res, self.origin + iy0 * self.res

    def render_bgra(self, margin_m=1.0):
        """Transparent image (north up) + metadata: x0/y0 are the world coords of the bottom-left corner."""
        c = self.crop(margin_m)
        if c is None:
            return None, None
        sub, x0, y0 = c
        h, w = sub.shape
        img = np.zeros((h, w, 4), np.uint8)
        free = sub < -0.4
        occ = sub > 0.4
        img[free, :3] = FREE_BGR
        img[free, 3] = np.clip(-sub[free] / 2.5, 0.35, 0.95) * 255
        img[occ, :3] = OCCUPIED_BGR
        img[occ, 3] = np.clip(sub[occ] / 2.0, 0.45, 1.0) * 255
        meta = {'x0': round(x0, 4), 'y0': round(y0, 4), 'w': w, 'h': h, 'res': self.res, 'version': self.version}
        return img[::-1].copy(), meta

    def png(self, margin_m=1.0, opaque=False, scale=1):
        img, meta = self.render_bgra(margin_m)
        if img is None:
            return None, None
        if opaque:
            alpha = img[:, :, 3:4].astype(np.float32) / 255.0
            bg = np.array(BACKGROUND_BGR, np.float32)
            img = (img[:, :, :3] * alpha + bg * (1 - alpha)).astype(np.uint8)
        if scale > 1:
            img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
        ok, buf = cv2.imencode('.png', img)
        return (buf.tobytes() if ok else None), meta

    def save_npz(self, path, **extra):
        with self._lock:
            np.savez_compressed(path, logodds=self.L, resolution=self.res, origin=self.origin, **extra)

    def load_npz(self, path):
        data = np.load(path)
        with self._lock:
            self.L = data['logodds'].astype(np.float32)
            self.n = self.L.shape[0]
            self.res = float(data['resolution'])
            self.origin = float(data['origin'])
            nz = np.argwhere(self.L != 0)
            self.bbox = None if not len(nz) else [int(nz[:, 1].min()), int(nz[:, 0].min()),
                                                  int(nz[:, 1].max()), int(nz[:, 0].max())]
            self.version += 1
        return data
