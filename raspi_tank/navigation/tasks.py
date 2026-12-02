"""Automatic driving tasks: go to a point, wait, run a plan (a sequence of steps).

They run in the DriveController loop (50 Hz): step() must be quick. Routes are computed by
the Navigator's planner thread and handed over with route_ready().
"""
import bisect
import math
import time

from raspi_tank.drive import Task


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class GotoTask(Task):
    """Follow a route to a point (pure pursuit), recomputing it while the map grows."""
    name = 'goto'
    ROTATE_ON = math.radians(45)     # turn in place above this heading error ...
    ROTATE_OFF = math.radians(12)    # ... until it is below this

    def __init__(self, nav, goal, goal_name=None, route=None):
        super().__init__()
        self.nav = nav
        self.conf = nav.conf
        self.goal = (float(goal[0]), float(goal[1]))
        self.goal_name = goal_name
        self.label = 'Vai a %s' % (goal_name or '(%.1f, %.1f)' % self.goal)
        self._initial_route = route
        self.route = None
        self._pending = None
        self._idx = 0
        self._rotating = False
        self._blocked_since = None
        self._last_request = -math.inf
        self._failures = 0
        self.remaining = None
        self.on_unknown = False

    # ------------------------------------------------------------------ routes
    def start(self, now):
        super().start(now)
        if self._initial_route is not None and self._initial_route.get('ok'):
            self._adopt(self._initial_route)
            self._last_request = now
        else:
            self._request(now)

    def _request(self, now):
        self._last_request = now
        self.nav.request_route(self)

    def route_ready(self, route):
        """Called by the planner thread."""
        self._pending = route

    def _adopt(self, route):
        path = route['path']
        cum = [0.0]
        for a in range(1, len(path)):
            cum.append(cum[-1] + math.hypot(path[a][0] - path[a - 1][0], path[a][1] - path[a - 1][1]))
        self.route, self._cum, self._idx = route, cum, 0
        if self.remaining is None:
            self._total = max(cum[-1], 1e-3)
        self.nav.show_route(self, route)

    def cancel(self):
        self.nav.show_route(self, None)

    # ------------------------------------------------------------------ control
    def step(self, now, dt):
        conf = self.conf
        if self._pending is not None:
            route, self._pending = self._pending, None
            if route['ok']:
                self._adopt(route)
                self._failures = 0
            else:
                self._failures += 1
                if self.route is None or self._failures >= 3:
                    self.result = {'ok': False, 'error': route['error']}
                    return None
        if self.route is None:
            if now - self.t0 > 15.0:
                self.result = {'ok': False, 'error': 'percorso non calcolato'}
                return None
            return 0.0, 0.0

        x, y, th = self.nav.pose.get()
        gx, gy = self.goal
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal < conf['goal_tolerance_m']:
            self.progress = 1.0
            self.result = {'ok': True, 'goal': self.goal_name, 'error_m': round(dist_goal, 3)}
            return None

        path, cum = self.route['path'], self._cum
        # nearest point, searching ahead of the last one (the route never goes back)
        best, best_d = self._idx, math.inf
        for a in range(self._idx, min(len(path), self._idx + 40)):
            d = (path[a][0] - x) ** 2 + (path[a][1] - y) ** 2
            if d < best_d:
                best, best_d = a, d
        self._idx = best
        off = math.sqrt(best_d)
        self.remaining = off + cum[-1] - cum[best]
        self.progress = max(0.0, min(1.0, 1.0 - self.remaining / self._total))
        self.on_unknown = bool(self.route['unknown'][best])

        # recompute the route: periodically (the map grows), when off the route, when blocked
        blocked = self.drive.blocked
        if blocked:
            self._blocked_since = self._blocked_since or now
        else:
            self._blocked_since = None
        since = now - self._last_request
        blocked_for = now - self._blocked_since if self._blocked_since else 0.0
        if self._pending is None and (since > conf['replan_s'] or (off > 0.3 and since > 0.5)
                                      or (blocked_for > 1.0 and since > 1.0)):
            self._request(now)
        if blocked_for > conf['blocked_timeout_s']:
            self.result = {'ok': False, 'error': 'strada bloccata da un ostacolo'}
            return None

        # target: a point lookahead_m further along the route
        if dist_goal < conf['lookahead_m'] or best == len(path) - 1:
            tx, ty = gx, gy
        else:
            k = bisect.bisect_left(cum, cum[best] + conf['lookahead_m'])
            tx, ty = path[min(k, len(path) - 1)]
        e = _wrap(math.atan2(ty - y, tx - x) - th)

        if self._rotating and abs(e) < self.ROTATE_OFF:
            self._rotating = False
        elif not self._rotating and abs(e) > self.ROTATE_ON:
            self._rotating = True
        if self._rotating:
            return 0.0, math.copysign(min(0.4, 0.2 + 0.35 * abs(e)), e)

        speed = min(conf['speed'], self.drive.speed_limit)
        if self.on_unknown:
            speed = min(speed, conf['unknown_speed'])
        if dist_goal < 0.4:
            speed *= max(0.45, dist_goal / 0.4)
        throttle = speed * max(0.3, math.cos(e))
        turn = max(-0.45, min(0.45, 1.2 * e))
        return throttle, turn

    def status(self):
        s = super().status()
        s['goal'] = self.goal_name
        if self.remaining is not None:
            s['remaining_m'] = round(self.remaining, 2)
        s['unknown'] = self.on_unknown
        s['planning'] = self.route is None
        return s


class WaitTask(Task):
    name = 'wait'

    def __init__(self, seconds):
        super().__init__()
        self.seconds = float(seconds)
        self.label = 'Attendo %g s' % self.seconds

    def step(self, now, dt):
        elapsed = now - self.t0
        self.progress = min(1.0, elapsed / max(self.seconds, 1e-3))
        if elapsed >= self.seconds:
            self.result = {'ok': True}
            return None
        return 0.0, 0.0

    def status(self):
        s = super().status()
        if hasattr(self, 't0'):
            s['left_s'] = max(0, math.ceil(self.seconds - (time.monotonic() - self.t0)))
        return s


def step_label(step):
    t = step.get('type')
    if t == 'goto':
        return 'vai a %s' % step.get('target')
    if t == 'wait':
        return 'attendi %g s' % float(step.get('seconds', 0))
    if t == 'scan':
        return 'scansione 360°'
    return str(t)


class PlanTask(Task):
    """Run the steps of a plan in order, optionally over and over."""
    name = 'plan'

    def __init__(self, nav, plan_name, steps, repeat=False):
        super().__init__()
        self.nav = nav
        self.plan_name = plan_name
        self.steps = list(steps)
        self.repeat = bool(repeat)
        self.label = 'Piano %s' % plan_name
        self.index = 0
        self.lap = 1
        self.sub = None

    def start(self, now):
        super().start(now)
        self._start_step(now)

    def _start_step(self, now):
        self.sub = self.nav.make_step_task(self.steps[self.index])
        self.sub.drive = self.drive
        self.sub.start(now)

    def step(self, now, dt):
        sub = self.sub
        if isinstance(sub, _Failed):
            self.result = {'ok': False, 'error': 'passo %d (%s): %s'
                           % (self.index + 1, step_label(self.steps[self.index]), sub.error)}
            return None
        out = sub.step(now, dt)
        self.progress = (self.index + sub.progress) / len(self.steps)
        if out is not None:
            return out
        sub.cancel()
        res = sub.result or {'ok': True}
        if not res.get('ok'):
            self.result = {'ok': False, 'error': 'passo %d (%s): %s'
                           % (self.index + 1, step_label(self.steps[self.index]), res.get('error'))}
            return None
        self.index += 1
        if self.index >= len(self.steps):
            if not self.repeat:
                self.progress = 1.0
                self.result = {'ok': True, 'plan': self.plan_name}
                return None
            self.index = 0
            self.lap += 1
        self._start_step(now)
        return 0.0, 0.0

    def cancel(self):
        if self.sub is not None:
            self.sub.cancel()

    def status(self):
        s = super().status()
        s.update(plan=self.plan_name, step=self.index + 1, steps=len(self.steps), lap=self.lap,
                 repeat=self.repeat, step_label=step_label(self.steps[self.index]))
        if self.sub is not None and not isinstance(self.sub, _Failed):
            sub = self.sub.status()
            for key in ('remaining_m', 'unknown', 'goal', 'planning'):
                if key in sub:
                    s[key] = sub[key]
            if isinstance(self.sub, WaitTask):
                s['left_s'] = sub.get('left_s')
        return s


class _Failed(Task):
    """Placeholder for a step that cannot start (unknown point...): the plan stops on it."""
    name = 'failed'

    def __init__(self, error):
        super().__init__()
        self.error = error

    def step(self, now, dt):
        return None
