"""Route planning on the occupancy grid.

The map is resampled to navigation cells (10 cm). A cell is:
  * an obstacle if any map cell in it is occupied;
  * free if most of it has been seen free;
  * unexplored otherwise.

A* looks for the cheapest route:
  * cells closer to an obstacle than the robot radius are forbidden;
  * cells closer than the preferred clearance cost more, so the route keeps to the middle of
    corridors and doors;
  * unexplored cells cost more, so they are crossed only when there is no explored way.

Every route also reports what makes it risky (see assess()):
  * metres through unexplored cells;
  * the narrowest point;
  * an unexplored goal;
  * its length, because without encoders the position error grows with the distance driven.
"""
import heapq
import math

import cv2
import numpy as np

from raspi_tank.config import navigation as nav_conf

FREE, UNKNOWN, OCCUPIED = 0, 1, 2
OCC_L, FREE_L = 0.4, -0.2          # log-odds thresholds of a map cell
START_RELAX_M = 0.25               # around the robot the map may be wrong: never trap it there
SQRT2 = math.sqrt(2.0)
NEIGHBOURS = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
              (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2))


class NavGrid:
    """The occupancy grid resampled for planning: the explored area plus the given points."""

    def __init__(self, grid, points=(), conf=nav_conf, margin_m=1.0):
        self.conf = conf
        f = max(1, int(round(conf['cell_m'] / grid.res)))
        self.res = f * grid.res
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        b = grid.explored_bounds()
        if b is not None:
            xs += [b[0], b[2]]
            ys += [b[1], b[3]]
        if not xs:
            xs, ys = [0.0], [0.0]
        sub, self.x0, self.y0 = grid.region(min(xs) - margin_m, min(ys) - margin_m,
                                            max(xs) + margin_m, max(ys) + margin_m)
        h, w = sub.shape
        self.h, self.w = max(1, -(-h // f)), max(1, -(-w // f))
        padded = np.zeros((self.h * f, self.w * f), np.float32)
        padded[:h, :w] = sub
        blocks = lambda m: m.reshape(self.h, f, self.w, f)
        occ = blocks(padded > OCC_L).any(axis=(1, 3))
        free = blocks(padded < FREE_L).sum(axis=(1, 3)) * 2 >= f * f
        self.state = np.full((self.h, self.w), UNKNOWN, np.uint8)
        self.state[free] = FREE
        self.state[occ] = OCCUPIED
        # distance from each cell centre to the nearest obstacle surface [m]
        if occ.any():
            d = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5)
            self.clearance = d * self.res - self.res / 2.0
        else:
            self.clearance = np.full((self.h, self.w), np.inf, np.float32)
        radius, pref = conf['robot_radius_m'], conf['clearance_m']
        near = np.clip((pref - self.clearance) / max(pref - radius, 1e-3), 0.0, 1.0)
        self.cost = 1.0 + 4.0 * near ** 2 + np.where(self.state == UNKNOWN, conf['unknown_cost'], 0.0)
        self.blocked = occ | (self.clearance < radius)

    def cell(self, x, y):
        return int(math.floor((y - self.y0) / self.res)), int(math.floor((x - self.x0) / self.res))

    def center(self, i, j):
        return self.x0 + (j + 0.5) * self.res, self.y0 + (i + 0.5) * self.res

    def inside(self, i, j):
        return 0 <= i < self.h and 0 <= j < self.w


def _snap_goal(ng, gi, gj, blocked, max_m=0.3):
    """Nearest allowed cell within max_m of the goal cell, or None."""
    if ng.inside(gi, gj) and not blocked[gi, gj]:
        return gi, gj
    k = int(math.ceil(max_m / ng.res))
    best = None
    for i in range(gi - k, gi + k + 1):
        for j in range(gj - k, gj + k + 1):
            if ng.inside(i, j) and not blocked[i, j]:
                d = (i - gi) ** 2 + (j - gj) ** 2
                if d <= k * k and (best is None or d < best[0]):
                    best = (d, i, j)
    return None if best is None else best[1:]


def plan(ng, start, goal):
    """A* from start to goal (world coordinates) on a NavGrid. Returns a route dict."""
    si, sj = ng.cell(*start)
    if not ng.inside(si, sj):
        return {'ok': False, 'error': 'il robot è fuori dalla mappa'}
    gi0, gj0 = ng.cell(*goal)
    blocked = ng.blocked.copy()
    cost = ng.cost.copy()
    # The robot is where it is, whatever the map says (position error, mapping noise): around
    # it, cells too close to obstacles are allowed (but expensive) so it can always move away.
    k = int(math.ceil(START_RELAX_M / ng.res))
    i0, i1, j0, j1 = max(0, si - k), min(ng.h, si + k + 1), max(0, sj - k), min(ng.w, sj + k + 1)
    ii, jj = np.mgrid[i0:i1, j0:j1]
    disc = (ii - si) ** 2 + (jj - sj) ** 2 <= k * k
    relax = disc & blocked[i0:i1, j0:j1] & (ng.state[i0:i1, j0:j1] != OCCUPIED)
    blocked[i0:i1, j0:j1][relax] = False
    cost[i0:i1, j0:j1][relax] += 10.0
    blocked[si, sj] = False
    snapped = _snap_goal(ng, gi0, gj0, blocked)
    if snapped is None:
        return {'ok': False, 'error': "l'obiettivo è dentro o troppo vicino a un ostacolo"}
    gi, gj = snapped

    W = ng.w
    costs = cost.ravel().tolist()
    blk = blocked.ravel().tolist()
    s, g = si * W + sj, gi * W + gj

    def h(i, j):
        di, dj = abs(i - gi), abs(j - gj)
        return (di + dj) + (SQRT2 - 2.0) * min(di, dj)

    best = {s: 0.0}
    came = {}
    closed = bytearray(ng.h * W)
    heap = [(h(si, sj), 0.0, s)]
    found = False
    while heap:
        _, gc, cur = heapq.heappop(heap)
        if closed[cur]:
            continue
        closed[cur] = 1
        if cur == g:
            found = True
            break
        ci, cj = divmod(cur, W)
        for di, dj, d in NEIGHBOURS:
            ni, nj = ci + di, cj + dj
            if ni < 0 or nj < 0 or ni >= ng.h or nj >= W:
                continue
            n = ni * W + nj
            if blk[n] or closed[n]:
                continue
            if di and dj and (blk[ci * W + nj] or blk[ni * W + cj]):
                continue        # no corner cutting
            nc = gc + d * 0.5 * (costs[cur] + costs[n])
            if nc < best.get(n, math.inf):
                best[n] = nc
                came[n] = cur
                heapq.heappush(heap, (nc + h(ni, nj), nc, n))
    if not found:
        return {'ok': False, 'error': 'nessun percorso: passaggi chiusi o troppo stretti per il robot'}

    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    cells.reverse()
    rc = [divmod(c, W) for c in cells]
    pts = [ng.center(i, j) for i, j in rc]
    goal_pt = (float(goal[0]), float(goal[1])) if (gi, gj) == (gi0, gj0) else ng.center(gi, gj)
    pts[0] = (float(start[0]), float(start[1]))
    if len(pts) > 1:
        pts[-1] = goal_pt
    else:
        pts.append(goal_pt)
        rc.append((gi, gj))
    unknown = [bool(ng.state[i, j] == UNKNOWN) for i, j in rc]
    length = unknown_m = 0.0
    for a in range(1, len(pts)):
        seg = math.hypot(pts[a][0] - pts[a - 1][0], pts[a][1] - pts[a - 1][1])
        length += seg
        if unknown[a]:
            unknown_m += seg
    # narrowest point, away from the start (there the map is relaxed anyway)
    far = [(i, j) for i, j in rc if (i - si) ** 2 + (j - sj) ** 2 > k * k]
    min_clear = min((float(ng.clearance[i, j]) for i, j in far), default=math.inf)
    return {
        'ok': True,
        'path': [(round(x, 3), round(y, 3)) for x, y in pts],
        'unknown': unknown,
        'length_m': round(length, 2),
        'unknown_m': round(unknown_m, 2),
        'min_clearance_m': None if math.isinf(min_clear) else round(min_clear, 2),
        'goal': (round(goal_pt[0], 3), round(goal_pt[1], 3)),
        'goal_moved_m': round(math.hypot(goal_pt[0] - goal[0], goal_pt[1] - goal[1]), 2),
        'goal_unknown': bool(ng.state[gi, gj] == UNKNOWN),
    }


def plan_route(grid, start, goal, conf=nav_conf):
    return plan(NavGrid(grid, [start, goal], conf), start, goal)


def assess(route, conf=nav_conf, leg=None):
    """Warnings (Italian, for the GUI) about what makes a route risky."""
    p = '%s: ' % leg if leg else ''
    if not route['ok']:
        return [p + route['error']]
    out = []
    if route['unknown_m'] > conf['warn_unknown_m']:
        out.append(p + 'mappa incompleta, %.1f m del percorso passano in zone non esplorate'
                   % route['unknown_m'])
    if route['goal_unknown']:
        out.append(p + "l'obiettivo è in una zona non ancora esplorata")
    c = route['min_clearance_m']
    if c is not None and c - conf['robot_radius_m'] < conf['warn_narrow_m']:
        out.append(p + 'passaggio stretto: un ostacolo a %d cm dal centro del robot' % round(c * 100))
    if route['goal_moved_m'] > 0.05:
        out.append(p + "obiettivo troppo vicino a un ostacolo: spostato di %d cm" % round(route['goal_moved_m'] * 100))
    return out


def drift_warning(total_m, conf=nav_conf):
    if total_m < conf['warn_length_m']:
        return None
    return ('tragitto lungo (%.1f m): senza encoder la posizione può sbagliare fino a circa %d cm'
            % (total_m, round(total_m * conf['drift_per_m'] * 100)))


def simplify(path):
    """Drop the points in the middle of straight stretches (for display)."""
    if len(path) < 3:
        return list(path)
    out = [path[0]]
    for a in range(1, len(path) - 1):
        d0 = (path[a][0] - out[-1][0], path[a][1] - out[-1][1])
        d1 = (path[a + 1][0] - path[a][0], path[a + 1][1] - path[a][1])
        if abs(d0[0] * d1[1] - d0[1] * d1[0]) > 1e-6:
            out.append(path[a])
    out.append(path[-1])
    return out
