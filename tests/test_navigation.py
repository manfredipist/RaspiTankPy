import math
import time

import numpy as np
import pytest

from raspi_tank.config import navigation as NAV
from raspi_tank.drive import DriveController
from raspi_tank.mapping.grid import OccupancyGrid
from raspi_tank.navigation import Navigator, assess, plan_route
from raspi_tank.navigation.planner import drift_warning
from raspi_tank.navigation.tasks import GotoTask, PlanTask, WaitTask


def paint(grid, x0, y0, x1, y1, value):
    """Set the map cells of a world rectangle to a log-odds value."""
    r, o = grid.res, grid.origin
    ix0, iy0 = int((x0 - o) / r), int((y0 - o) / r)
    ix1, iy1 = int(math.ceil((x1 - o) / r)), int(math.ceil((y1 - o) / r))
    grid.L[iy0:iy1, ix0:ix1] = value
    grid._touch(np.array([ix0, ix1 - 1]), np.array([iy0, iy1 - 1]))


def wall(grid, x0, y0, x1, y1):
    paint(grid, x0, y0, x1, y1, 3.0)


def two_rooms(door=(0.8, 1.6)):
    """Two explored 3 x 3 m rooms side by side; the wall between them (x = 3) has a door."""
    g = OccupancyGrid(size_m=20, resolution=0.05)
    paint(g, 0, 0, 6, 3, -2.0)
    for x0, y0, x1, y1 in [(-0.05, -0.05, 6.05, 0), (-0.05, 3, 6.05, 3.05), (-0.05, 0, 0, 3), (6, 0, 6.05, 3)]:
        wall(g, x0, y0, x1, y1)
    if door is None:
        wall(g, 3, 0, 3.05, 3)
    else:
        wall(g, 3, 0, 3.05, door[0])
        wall(g, 3, door[1], 3.05, 3)
    return g


def test_route_goes_through_the_door_and_keeps_away_from_walls():
    g = two_rooms()
    r = plan_route(g, (1.0, 2.5), (5.0, 2.5))
    assert r['ok']
    ys = [y for x, y in r['path'] if 2.9 < x < 3.15]
    assert ys and all(0.8 + 0.15 <= y <= 1.6 - 0.15 for y in ys)       # through the door, not the wall
    assert r['unknown_m'] == 0 and not r['goal_unknown']
    assert r['min_clearance_m'] >= NAV['robot_radius_m']
    assert r['length_m'] > 4.0
    assert assess(r) == []


def test_unexplored_area_is_crossed_only_with_a_warning():
    g = two_rooms()
    paint(g, 3.1, 0, 6, 3, 0.0)           # the right room has never been seen
    r = plan_route(g, (1.0, 1.2), (5.0, 1.2))
    assert r['ok'] and r['goal_unknown'] and r['unknown_m'] > 1.0
    text = ' '.join(assess(r))
    assert 'mappa incompleta' in text and 'non ancora esplorata' in text


def test_goal_in_a_wall_is_moved_or_refused():
    g = two_rooms()
    r = plan_route(g, (1.0, 1.2), (3.02, 2.5))      # on the wall, next to free space
    assert r['ok'] and 0.05 < r['goal_moved_m'] <= 0.3
    assert any('spostato' in w for w in assess(r))
    wall(g, 1.5, 1.5, 2.5, 2.5)                      # a thick block: nothing free within 30 cm
    r = plan_route(g, (0.5, 0.5), (2.0, 2.0))
    assert not r['ok'] and 'ostacolo' in r['error']


def test_closed_room_has_no_route():
    g = two_rooms(door=None)
    r = plan_route(g, (1.0, 1.2), (5.0, 1.2))
    assert not r['ok'] and 'nessun percorso' in r['error']


def test_narrow_passage_is_reported():
    g = two_rooms(door=(1.0, 1.45))                  # 45 cm door: passable, but tight
    r = plan_route(g, (1.0, 1.2), (5.0, 1.2))
    assert r['ok']
    assert any('passaggio stretto' in w for w in assess(r))
    g = two_rooms(door=(1.0, 1.25))                  # 25 cm: the robot does not fit
    assert not plan_route(g, (1.0, 1.2), (5.0, 1.2))['ok']


def test_robot_pressed_against_a_wall_can_still_leave():
    g = two_rooms()
    r = plan_route(g, (0.12, 1.5), (2.0, 1.5))       # 12 cm from the wall: inside the robot radius
    assert r['ok']


def test_planning_is_fast_enough_for_a_house():
    g = OccupancyGrid(size_m=30, resolution=0.05)
    paint(g, -7, -6, 7, 6, -2.0)                     # 14 x 12 m explored
    for k in range(-6, 7, 2):                        # walls with a door each
        wall(g, k, -6, k + 0.05, 4.5)
    t0 = time.perf_counter()
    r = plan_route(g, (-6.5, -5), (6.5, -5))
    assert r['ok']
    assert time.perf_counter() - t0 < 1.0


def test_drift_warning_only_for_long_trips():
    assert drift_warning(2.0) is None
    assert 'cm' in drift_warning(12.0)


# ---------------------------------------------------------------------- navigator + tasks (no threads)
class FakePose:
    def __init__(self, x=0.0, y=0.0, th=0.0):
        self.x, self.y, self.th = x, y, th

    def get(self):
        return self.x, self.y, self.th


class FakeMotor:
    def drive(self, left, right):
        self.lr = (left, right)

    def stop(self):
        pass


def navigator(tmp_path=None):
    g = two_rooms()
    pose = FakePose(1.0, 1.2)
    drive = DriveController(FakeMotor())
    store = str(tmp_path / 'nav.json') if tmp_path else None
    nav = Navigator(g, pose, drive, scan_factory=lambda: WaitTask(0.01), store_file=store)
    return nav, pose, drive


def test_points_and_plans_are_validated_and_saved(tmp_path):
    nav, _, _ = navigator(tmp_path)
    assert nav.add_waypoint(1, 2) == 'A'
    assert nav.add_waypoint(5, 2) == 'B'
    with pytest.raises(ValueError):
        nav.add_waypoint(1, 1, name='A')
    nav.save_plan('giro', [{'type': 'goto', 'target': 'A'}, {'type': 'wait', 'seconds': 15},
                           {'type': 'goto', 'target': 'B'}, {'type': 'goto', 'target': 'A'}])
    with pytest.raises(ValueError):
        nav.save_plan('x', [{'type': 'goto', 'target': 'Z'}])
    with pytest.raises(ValueError):
        nav.save_plan('x', [{'type': 'wait', 'seconds': -1}])
    nav.rename_waypoint('A', 'Cucina')
    assert nav.plans['giro']['steps'][0] == {'type': 'goto', 'target': 'Cucina'}
    again = Navigator(nav.grid, nav.pose, nav.drive, nav.scan_factory, store_file=str(tmp_path / 'nav.json'))
    assert again.waypoints == {'Cucina': [1.0, 2.0], 'B': [5.0, 2.0]}
    assert again.plans['giro']['steps'][1] == {'type': 'wait', 'seconds': 15.0}


def test_goto_asks_for_confirmation_on_an_incomplete_map():
    nav, _, drive = navigator()
    paint(nav.grid, 3.1, 0, 6, 3, 0.0)
    nav.add_waypoint(5.0, 1.2)
    res = nav.goto('A')
    assert not res['ok'] and res['needs_confirm'] and res['preview']
    assert any('mappa incompleta' in w for w in res['warnings'])
    assert drive._task is None
    res = nav.goto('A', confirm=True)
    assert res['ok'] and isinstance(drive._task, GotoTask)


def test_plan_check_reports_each_leg():
    nav, _, drive = navigator()
    nav.add_waypoint(2.0, 2.0)
    nav.add_waypoint(5.0, 2.0)
    nav.save_plan('giro', [{'type': 'goto', 'target': 'A'}, {'type': 'wait', 'seconds': 15},
                           {'type': 'goto', 'target': 'B'}, {'type': 'goto', 'target': 'A'}], repeat=True)
    error, warnings, previews = nav.check_plan('giro')
    assert error is None and len(previews) == 3        # here -> A, A -> B, B -> A
    assert any('si ripete' in w for w in warnings)      # drift grows lap after lap
    nav.delete_waypoint('B')
    res = nav.run_plan('giro', confirm=True)
    assert not res['ok'] and 'B' in res['error']


class KinematicRobot:
    """Ideal tank for the follower: integrates the commands the controller applies."""
    def __init__(self, pose, drive, vmax=0.25, width=0.15):
        self.pose, self.drive, self.vmax, self.width = pose, drive, vmax, width

    def run(self, task, seconds, dt=0.02):
        t = 0.0
        task.drive = self.drive
        task.start(t)
        while t < seconds:
            out = task.step(t, dt)
            if out is None:
                return task.result
            th, tu = out
            left, right = th - tu, th + tu
            m = max(1.0, abs(left), abs(right))
            vl, vr = left / m * self.vmax, right / m * self.vmax
            v, w = (vl + vr) / 2, (vr - vl) / self.width
            self.pose.th += w * dt
            self.pose.x += v * math.cos(self.pose.th) * dt
            self.pose.y += v * math.sin(self.pose.th) * dt
            t += dt
        return {'ok': False, 'error': 'timeout'}


def test_follower_drives_through_the_door_to_the_goal():
    nav, pose, drive = navigator()
    route = plan_route(nav.grid, (pose.x, pose.y), (5.0, 2.5))
    task = GotoTask(nav, (5.0, 2.5), 'B', route=route)
    res = KinematicRobot(pose, drive).run(task, 90)
    assert res['ok'], res
    assert math.hypot(pose.x - 5.0, pose.y - 2.5) < NAV['goal_tolerance_m'] + 0.02


def test_plan_runs_its_steps_in_order():
    nav, pose, drive = navigator()
    nav.add_waypoint(2.0, 2.0)
    nav.add_waypoint(1.0, 1.0)
    nav.save_plan('p', [{'type': 'goto', 'target': 'A'}, {'type': 'wait', 'seconds': 0.5},
                        {'type': 'scan'}, {'type': 'goto', 'target': 'B'}])

    def plan_now(task):           # the planner thread, synchronously
        task.route_ready(nav.plan_route((pose.x, pose.y), task.goal))
    nav.request_route = plan_now
    task = PlanTask(nav, 'p', nav.plans['p']['steps'])
    res = KinematicRobot(pose, drive).run(task, 120)
    assert res['ok'], res
    assert math.hypot(pose.x - 1.0, pose.y - 1.0) < 0.15


def test_session_keeps_map_position_and_trail(tmp_path):
    from raspi_tank.mapping.pose import PoseEstimator
    from raspi_tank.session import Session

    class Drive:
        def linear(self):
            return 0.0

    class IMU:
        ready = False

    g = two_rooms()
    pose = PoseEstimator(IMU(), Drive())
    pose.place(1.5, 2.0, 0.7, trail=[(0.0, 0.0), (1.0, 1.0), (1.5, 2.0)])
    path = str(tmp_path / 'session.npz')
    assert Session(path, g, pose).save()
    g2, pose2 = OccupancyGrid(size_m=20, resolution=0.05), PoseEstimator(IMU(), Drive())
    info = Session(path, g2, pose2).restore()
    assert info['restored']
    assert np.array_equal(g.L, g2.L) and g2.bbox == g.bbox
    assert pose2.get() == pytest.approx((1.5, 2.0, 0.7))
    assert pose2.trail_points()[-2:] == [1.5, 2.0]
    assert Session(str(tmp_path / 'none.npz'), g2, pose2).restore() is None
