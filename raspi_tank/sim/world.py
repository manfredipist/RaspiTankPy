"""2-D world made of vertical segments (walls and furniture) with ray casting."""
import numpy as np


class World:
    def __init__(self, segments, heights, colors):
        self.seg = np.asarray(segments, dtype=np.float64)          # (N, 4): x1, y1, x2, y2
        self.height = np.asarray(heights, dtype=np.float64)        # (N,)
        self.color = np.asarray(colors, dtype=np.float64)          # (N, 3) BGR
        d = self.seg[:, 2:] - self.seg[:, :2]
        self.length = np.hypot(d[:, 0], d[:, 1])

    def raycast(self, ox, oy, angles, max_range=50.0, mask=None):
        """Distance, segment index and position along the segment (m) for each ray angle."""
        seg = self.seg if mask is None else self.seg[mask]
        idx_map = np.arange(len(self.seg)) if mask is None else np.flatnonzero(mask)
        angles = np.atleast_1d(angles)
        dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
        px, py = seg[None, :, 0], seg[None, :, 1]
        sx, sy = (seg[:, 2] - seg[:, 0])[None, :], (seg[:, 3] - seg[:, 1])[None, :]
        denom = dx * sy - dy * sx
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((px - ox) * sy - (py - oy) * sx) / denom
            u = ((px - ox) * dy - (py - oy) * dx) / denom
        valid = (np.abs(denom) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
        t = np.where(valid, t, np.inf)
        best = np.argmin(t, axis=1)
        rows = np.arange(len(angles))
        dist = t[rows, best]
        along = np.where(np.isfinite(dist), u[rows, best] * np.hypot(sx[0, best], sy[0, best]), 0.0)
        dist = np.minimum(dist, max_range)
        return dist, idx_map[best], along

    def clearance(self, x, y):
        """Distance from a point to the nearest segment."""
        p = np.array([x, y])
        a, b = self.seg[:, :2], self.seg[:, 2:]
        ab = b - a
        t = np.clip(np.einsum('ij,ij->i', p - a, ab) / np.maximum(np.einsum('ij,ij->i', ab, ab), 1e-12), 0, 1)
        closest = a + ab * t[:, None]
        return float(np.min(np.hypot(*(closest - p).T)))


def _box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def apartment():
    """A ~9 x 7 m flat: living room, kitchen, bedroom, hallway, with some furniture."""
    wall_c = (196, 204, 210)
    walls = [
        # outer walls
        (0, 0, 9, 0), (9, 0, 9, 7), (9, 7, 0, 7), (0, 7, 0, 0),
        # living | kitchen (door 1.8-2.7)
        (5, 0, 5, 1.8), (5, 2.7, 5, 4.2),
        # kitchen | hallway (door 6.2-7.1)
        (5, 3.2, 6.2, 3.2), (7.1, 3.2, 9, 3.2),
        # living | north rooms (door 2.0-2.9)
        (0, 4.2, 2.0, 4.2), (2.9, 4.2, 5, 4.2),
        # hallway | bedroom (door 5.0-5.9)
        (5, 4.2, 5, 5.0), (5, 5.9, 5, 7),
        # small closet in the north-west room
        (3.2, 7, 3.2, 5.6), (3.2, 5.6, 2.2, 5.6),
    ]
    tints = [(196, 204, 210), (170, 190, 205), (205, 196, 180), (180, 205, 196)]
    furniture = [
        (_box(0.4, 0.3, 2.4, 1.2), 0.45, (70, 90, 150)),     # sofa
        (_box(2.9, 2.2, 3.9, 3.0), 0.75, (60, 110, 160)),    # table (seen as a block)
        (_box(8.4, 0.3, 9.0, 2.6), 0.9, (150, 150, 150)),    # kitchen counter
        (_box(6.6, 5.0, 8.7, 7.0), 0.5, (150, 120, 190)),    # bed
        (_box(0.2, 6.3, 1.6, 7.0), 2.0, (90, 130, 170)),     # wardrobe
        (_box(4.3, 0.2, 4.8, 0.7), 0.6, (80, 160, 90)),      # plant pot
    ]
    segs, heights, colors = [], [], []
    for i, w in enumerate(walls):
        segs.append(w)
        heights.append(2.7)
        colors.append(tints[i % len(tints)] if i >= 4 else wall_c)
    for box, h, c in furniture:
        for s in box:
            segs.append(s)
            heights.append(h)
            colors.append(c)
    return World(segs, heights, colors)


# Start pose of the simulated robot (world frame) and magnetic environment
START_POSE = (1.6, 2.6, 0.0)
MAG_NORTH_DEG = 70.0          # direction of magnetic north in the world frame
MAG_H_UT = 23.5               # horizontal field (northern Italy)
MAG_V_UT = -40.0              # vertical field, pointing down
FRIDGE = (8.7, 3.0)           # magnetic disturbance
