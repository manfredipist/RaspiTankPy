import math

import numpy as np
import pytest

from raspi_tank.mapping.grid import OccupancyGrid
from raspi_tank.mapping.pose import PoseEstimator


def test_beam_marks_free_space_and_the_obstacle():
    g = OccupancyGrid(size_m=10, resolution=0.05)
    for _ in range(3):
        g.integrate_beam(0.0, 0.0, 0.0, 2.0, hit=True, fov=math.radians(15))
    ix, iy = g._indices(np.array([2.0, 1.0]), np.array([0.0, 0.0]))
    assert g.L[iy[0], ix[0]] > 1.0           # wall at 2 m
    assert g.L[iy[1], ix[1]] < -1.0          # free at 1 m
    ix, iy = g._indices(np.array([2.5]), np.array([0.0]))
    assert g.L[iy[0], ix[0]] == 0            # unknown behind the wall


def test_render_is_north_up_with_world_origin():
    g = OccupancyGrid(size_m=10, resolution=0.05)
    g.integrate_beam(0.0, 0.0, math.pi / 2, 1.0)      # wall 1 m north of the robot
    img, meta = g.render_bgra(margin_m=0)
    h = meta['h']
    # the occupied pixel must be in the top row of the image (north = up)
    from raspi_tank.mapping.grid import OCCUPIED_BGR
    occ = (img[:, :, :3] == OCCUPIED_BGR).all(axis=2) & (img[:, :, 3] > 0)
    occ_rows = np.nonzero(occ.any(axis=1))[0]
    assert occ_rows.min() == 0
    assert meta['y0'] + h * meta['res'] == pytest.approx(1.0, abs=0.06)


def test_png_and_npz_roundtrip(tmp_path):
    g = OccupancyGrid(size_m=10, resolution=0.05)
    g.integrate_beam(0.0, 0.0, 0.3, 1.5)
    png, meta = g.png(opaque=True, scale=2)
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    g.save_npz(str(tmp_path / 'm.npz'))
    g2 = OccupancyGrid(size_m=10, resolution=0.05)
    g2.load_npz(str(tmp_path / 'm.npz'))
    assert np.array_equal(g.L, g2.L) and g2.bbox == g.bbox


class FakeIMU:
    ready = True

    def __init__(self):
        self.yaw = 0.0

    def heading(self):
        return self.yaw, 1


class FakeDrive:
    def __init__(self):
        self.lin = 0.0

    def linear(self):
        return self.lin


def test_pose_uses_the_front_laser_to_correct_distance_and_learn_speed():
    imu, drive = FakeIMU(), FakeDrive()
    pose = PoseEstimator(imu, drive, max_speed_mps=0.30, max_range_m=3.6)
    pose.incidence_fn = lambda x, y, a: 0.0   # the map shows a wall facing the robot
    true_speed = 0.24                         # the robot is 25% slower than configured
    wall, x_true, t, i = 3.0, 0.0, 0.0, 0
    rng = np.random.default_rng(1)

    def drive_for(lin, seconds):
        nonlocal x_true, t, i
        drive.lin = lin
        for _ in range(int(seconds * 100)):   # IMU at 100 Hz
            i += 1
            t = i * 0.01
            x_true += lin * true_speed * 0.01
            pose.on_sensor('imu', t, None)
            if i % 5 == 0:                    # front laser at 20 Hz with 1 cm noise
                pose.on_sensor('laser', t, ('front', wall - x_true + rng.normal(0, 0.01)))

    drive_for(1.0, 10)                        # 2.4 m towards the wall
    x, y, th = pose.get()
    assert x == pytest.approx(x_true, abs=0.05)        # model alone would say 3.0 m
    for _ in range(3):                        # back and forth: 12 m in total
        drive_for(-1.0, 8)
        drive_for(1.0, 8)
    assert pose.speed_scale == pytest.approx(true_speed, rel=0.08)
    x, y, th = pose.get()
    assert x == pytest.approx(x_true, abs=0.05)


def test_pose_ignores_a_sudden_obstacle_in_front():
    imu, drive = FakeIMU(), FakeDrive()
    pose = PoseEstimator(imu, drive, max_speed_mps=0.20, max_range_m=3.6)
    drive.lin = 1.0
    x_true = 0.0
    for i in range(1, 201):
        t = i * 0.01
        x_true += 0.2 * 0.01
        pose.on_sensor('imu', t, None)
        if i % 5 == 0:
            r = 3.0 - x_true if i < 100 else 0.8 - x_true + 0.4   # a person steps in at t = 1 s
            pose.on_sensor('laser', t, ('front', r))
    assert pose.get()[0] == pytest.approx(x_true, abs=0.03)


def test_pose_heading_follows_imu_and_survives_wraparound():
    imu, drive = FakeIMU(), FakeDrive()
    pose = PoseEstimator(imu, drive)
    t = 0.0
    for k in range(400):                      # 2 full turns
        t += 0.01
        imu.yaw = math.remainder(k * math.radians(1.8), 2 * math.pi)
        pose.on_sensor('imu', t, None)
    assert pose.get()[2] == pytest.approx(math.radians(399 * 1.8), abs=1e-6)


def test_incidence_of_a_mapped_wall():
    g = OccupancyGrid(size_m=10, resolution=0.05)
    for y in np.linspace(-1, 1, 41):                  # wall along x = 2
        g.integrate_beam(0.0, y, 0.0, 2.0)
    assert g.incidence(2.0, 0.0, 0.0) == pytest.approx(0.0, abs=3)
    assert g.incidence(2.0, 0.0, math.radians(40)) == pytest.approx(40.0, abs=3)
    assert g.incidence(-3.0, 0.0, 0.0) is None        # nothing mapped there


def test_laser_cannot_overrule_the_model():
    """A cone grazing a surface parallel to the motion: range shrinks 3x faster than the travel."""
    imu, drive = FakeIMU(), FakeDrive()
    pose = PoseEstimator(imu, drive, max_speed_mps=0.20, max_range_m=3.6)
    drive.lin = 1.0
    x_true = 0.0
    for i in range(1, 201):
        t = i * 0.01
        x_true += 0.2 * 0.01
        pose.on_sensor('imu', t, None)
        if i % 5 == 0:
            pose.on_sensor('laser', t, ('front', 2.5 - 3 * x_true))
    assert pose.get()[0] < x_true * 1.35
    assert pose.speed_scale == pytest.approx(0.20)      # no map confirmation: nothing learned
