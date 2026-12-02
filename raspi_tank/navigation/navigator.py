"""Navigator: points on the map, plans, routes, and the checks made before starting.

Points (waypoints) belong to the current map: their coordinates are in its frame, so a map
reset deletes them. Plans are sequences of steps that refer to points by name and survive
map resets: {'type': 'goto', 'target': 'A'} | {'type': 'wait', 'seconds': 15} | {'type': 'scan'}.
"""
import json
import logging
import math
import os
import string
import threading

from raspi_tank.config import navigation as nav_conf, project_path
from raspi_tank.navigation.planner import NavGrid, assess, drift_warning, plan, simplify
from raspi_tank.navigation.tasks import GotoTask, PlanTask, WaitTask, _Failed

log = logging.getLogger('Navigator')

STEP_TYPES = ('goto', 'wait', 'scan')
NAME_MAX = 24
MAX_STEPS = 50


def _flat(path):
    return [v for p in path for v in (round(p[0], 3), round(p[1], 3))]


class Navigator:
    def __init__(self, grid, pose, drive, scan_factory, conf=nav_conf, store_file=None):
        self.grid = grid
        self.pose = pose
        self.drive = drive
        self.scan_factory = scan_factory
        self.conf = conf
        self.store_file = project_path(store_file) if store_file else None
        self.waypoints = {}        # name -> [x, y], in insertion order
        self.plans = {}            # name -> {'steps': [...], 'repeat': bool}
        self.route = None          # route of the running goto, for the GUI
        self._route_owner = None
        self.version = 0
        self._lock = threading.RLock()
        self._cv = threading.Condition()
        self._requests = []
        self._stopped = False
        self.load()

    # ------------------------------------------------------------------ planning
    def plan_route(self, start, goal):
        return plan(NavGrid(self.grid, [start, goal], self.conf), start, goal)

    def request_route(self, task):
        """Asynchronous: the planner thread calls task.route_ready(route)."""
        with self._cv:
            if task not in self._requests:
                self._requests.append(task)
            self._cv.notify()

    def run(self):
        log.info('Planner thread started')
        while True:
            with self._cv:
                while not self._requests and not self._stopped:
                    self._cv.wait(0.5)
                if self._stopped:
                    return
                task = self._requests.pop(0)
            x, y, _ = self.pose.get()
            try:
                route = self.plan_route((x, y), task.goal)
            except Exception as e:
                log.exception('Planning failed')
                route = {'ok': False, 'error': 'errore del pianificatore: %s' % e}
            task.route_ready(route)

    def stop(self):
        with self._cv:
            self._stopped = True
            self._cv.notify_all()

    def show_route(self, task, route):
        """The running goto shows its route on the map (None: it finished)."""
        with self._lock:
            if route is None:
                if self._route_owner is not task:
                    return
                self.route, self._route_owner = None, None
            else:
                self._route_owner = task
                self.route = {'path': _flat(simplify(route['path'])), 'goal': list(route['goal']),
                              'length_m': route['length_m'], 'unknown_m': route['unknown_m']}
            self.version += 1

    # ------------------------------------------------------------------ points
    @staticmethod
    def _clean_name(name):
        name = ' '.join(str(name).split())
        if not name:
            raise ValueError('il nome non può essere vuoto')
        if len(name) > NAME_MAX:
            raise ValueError('nome troppo lungo (max %d caratteri)' % NAME_MAX)
        return name

    def _next_name(self):
        for c in string.ascii_uppercase:
            if c not in self.waypoints:
                return c
        i = 1
        while 'P%d' % i in self.waypoints:
            i += 1
        return 'P%d' % i

    def add_waypoint(self, x, y, name=None):
        with self._lock:
            name = self._clean_name(name) if name else self._next_name()
            if name in self.waypoints:
                raise ValueError('esiste già un punto %s' % name)
            self.waypoints[name] = [round(float(x), 3), round(float(y), 3)]
            self._changed()
            return name

    def move_waypoint(self, name, x, y):
        with self._lock:
            self._get_point(name)
            self.waypoints[name] = [round(float(x), 3), round(float(y), 3)]
            self._changed()

    def rename_waypoint(self, name, new):
        with self._lock:
            self._get_point(name)
            new = self._clean_name(new)
            if new == name:
                return
            if new in self.waypoints:
                raise ValueError('esiste già un punto %s' % new)
            self.waypoints = {(new if k == name else k): v for k, v in self.waypoints.items()}
            for p in self.plans.values():
                for s in p['steps']:
                    if s.get('target') == name:
                        s['target'] = new
            self._changed()

    def delete_waypoint(self, name):
        with self._lock:
            self._get_point(name)
            del self.waypoints[name]
            self._changed()

    def clear_waypoints(self):
        with self._lock:
            if self.waypoints:
                self.waypoints = {}
                self._changed()

    def _get_point(self, name):
        if name not in self.waypoints:
            raise ValueError('il punto %s non esiste' % name)
        return self.waypoints[name]

    # ------------------------------------------------------------------ plans
    def save_plan(self, name, steps, repeat=False):
        name = self._clean_name(name)
        if not isinstance(steps, list) or not steps:
            raise ValueError('il piano non ha passi')
        if len(steps) > MAX_STEPS:
            raise ValueError('troppi passi (max %d)' % MAX_STEPS)
        clean = []
        with self._lock:
            for n, s in enumerate(steps, 1):
                t = s.get('type') if isinstance(s, dict) else None
                if t == 'goto':
                    target = str(s.get('target', ''))
                    self._get_point(target)
                    clean.append({'type': 'goto', 'target': target})
                elif t == 'wait':
                    sec = float(s.get('seconds', 0))
                    if not 0 < sec <= 3600:
                        raise ValueError('passo %d: attesa tra 1 s e 1 ora' % n)
                    clean.append({'type': 'wait', 'seconds': round(sec, 1)})
                elif t == 'scan':
                    clean.append({'type': 'scan'})
                else:
                    raise ValueError('passo %d: tipo sconosciuto %r' % (n, t))
            if not any(s['type'] == 'goto' for s in clean) and repeat:
                raise ValueError('un piano ripetuto deve avere almeno un "vai a"')
            self.plans[name] = {'steps': clean, 'repeat': bool(repeat)}
            self._changed()
        return name

    def delete_plan(self, name):
        with self._lock:
            if name not in self.plans:
                raise ValueError('il piano %s non esiste' % name)
            del self.plans[name]
            self._changed()

    def make_step_task(self, step):
        t = step['type']
        if t == 'goto':
            with self._lock:
                p = self.waypoints.get(step['target'])
            if p is None:
                return _Failed('il punto %s non esiste' % step['target'])
            return GotoTask(self, p, step['target'])
        if t == 'wait':
            return WaitTask(step['seconds'])
        return self.scan_factory()

    # ------------------------------------------------------------------ commands, with checks
    def _resolve(self, target):
        if isinstance(target, str):
            with self._lock:
                return tuple(self._get_point(target)), target
        x, y = float(target[0]), float(target[1])
        return (x, y), '(%.1f, %.1f)' % (x, y)

    def _pose_warnings(self):
        fn = getattr(self.pose, 'speed_uncertainty', None)
        sd = fn() if fn else 0.0
        if sd > 0.08:
            return ['velocità dei cingoli poco nota (±%d%%): la posizione sarà imprecisa. Usa "Calibra '
                    'velocità" davanti a un muro' % round(sd * 100)]
        return []

    def goto(self, target, confirm=False):
        goal, name = self._resolve(target)
        x, y, _ = self.pose.get()
        route = self.plan_route((x, y), goal)
        if not route['ok']:
            return {'ok': False, 'error': 'Vai a %s: %s' % (name, route['error'])}
        warnings = assess(route, self.conf) + self._pose_warnings()
        dw = drift_warning(route['length_m'], self.conf)
        if dw:
            warnings.append(dw)
        if warnings and not confirm:
            return {'ok': False, 'needs_confirm': True, 'title': 'Vai a %s' % name,
                    'warnings': warnings, 'preview': [_flat(simplify(route['path']))]}
        self.drive.start_task(GotoTask(self, goal, name, route=route))
        return {'ok': True, 'message': 'Vado a %s (%.1f m)' % (name, route['length_m'])}

    def check_plan(self, name):
        """Plan every leg from the current position: (error or None, warnings, previews)."""
        with self._lock:
            p = self.plans.get(name)
            if p is None:
                return 'il piano %s non esiste' % name, [], []
            steps = [dict(s) for s in p['steps']]
            repeat = p['repeat']
            points = dict(self.waypoints)
        targets = [s['target'] for s in steps if s['type'] == 'goto']
        for t in targets:
            if t not in points:
                return 'il punto %s non esiste più' % t, [], []
        x, y, _ = self.pose.get()
        ng = NavGrid(self.grid, [(x, y)] + [points[t] for t in targets], self.conf)
        legs = [('posizione attuale', (x, y), targets[0])] if targets else []
        for a in range(1, len(targets)):
            legs.append((targets[a - 1], points[targets[a - 1]], targets[a]))
        if repeat and len(targets) > 1 and targets[-1] != targets[0]:
            legs.append((targets[-1], points[targets[-1]], targets[0]))
        warnings, previews, lap = [], [], 0.0
        for a, (src_name, src, dst) in enumerate(legs):
            route = plan(ng, src, points[dst])
            label = '%s → %s' % (src_name, dst)
            if not route['ok']:
                return '%s: %s' % (label, route['error']), [], []
            warnings += assess(route, self.conf, leg=label)
            previews.append(_flat(simplify(route['path'])))
            if a > 0 or not repeat:
                lap += route['length_m']
        warnings += self._pose_warnings()
        if repeat:
            warnings.append('il piano si ripete: senza encoder l\'errore di posizione cresce a ogni giro '
                            '(giro di %.1f m, circa %d cm in più per giro)'
                            % (lap, round(lap * self.conf['drift_per_m'] * 100)))
        else:
            dw = drift_warning(lap, self.conf)
            if dw:
                warnings.append(dw)
        return None, warnings, previews

    def run_plan(self, name, confirm=False):
        error, warnings, previews = self.check_plan(name)
        if error:
            return {'ok': False, 'error': 'Piano %s: %s' % (name, error)}
        if warnings and not confirm:
            return {'ok': False, 'needs_confirm': True, 'title': 'Piano %s' % name,
                    'warnings': warnings, 'preview': previews}
        with self._lock:
            p = self.plans[name]
            task = PlanTask(self, name, [dict(s) for s in p['steps']], p['repeat'])
        self.drive.start_task(task)
        return {'ok': True, 'message': 'Piano %s avviato' % name}

    # ------------------------------------------------------------------ GUI + persistence
    def message(self):
        with self._lock:
            return {
                't': 'nav',
                'version': self.version,
                'waypoints': [{'name': k, 'x': v[0], 'y': v[1]} for k, v in self.waypoints.items()],
                'plans': [{'name': k, 'steps': v['steps'], 'repeat': v['repeat']} for k, v in self.plans.items()],
                'route': self.route,
            }

    def _changed(self):
        self.version += 1
        self.save()

    def load(self):
        if self.store_file is None:
            return
        try:
            with open(self.store_file) as f:
                data = json.load(f)
            self.waypoints = {str(k): [float(v[0]), float(v[1])] for k, v in data.get('waypoints', {}).items()}
            self.plans = {str(k): {'steps': list(v['steps']), 'repeat': bool(v.get('repeat'))}
                          for k, v in data.get('plans', {}).items()}
            log.info('Loaded %d point(s) and %d plan(s)', len(self.waypoints), len(self.plans))
        except FileNotFoundError:
            pass
        except Exception as e:
            log.warning('Cannot read %s: %s', self.store_file, e)

    def save(self):
        if self.store_file is None:
            return
        try:
            self.store_file.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.store_file.with_suffix('.tmp')
            with open(tmp, 'w') as f:
                json.dump({'waypoints': self.waypoints, 'plans': self.plans}, f, indent=1)
            os.replace(tmp, self.store_file)
        except Exception as e:
            log.warning('Cannot save %s: %s', self.store_file, e)
