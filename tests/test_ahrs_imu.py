import math

import numpy as np
import pytest

from raspi_tank.sensors.ahrs import Madgwick, quat_from_accel_mag
from raspi_tank.sensors.imu import IMU, _parse_axis_map

G = 9.80665
H, V = 23.5, -40.0          # horizontal / vertical earth field (uT), field points down


def field_in_body(yaw_deg):
    """Earth field seen by a level robot whose heading is yaw_deg (CCW from magnetic north)."""
    psi = math.radians(yaw_deg)
    return (H * math.cos(psi), -H * math.sin(psi), V)


def deg(euler):
    return tuple(math.degrees(a) for a in euler)


@pytest.mark.parametrize('yaw', [0, 45, 90, 179, -120])
def test_initial_orientation_from_accel_and_mag(yaw):
    f = Madgwick()
    f.reset(quat_from_accel_mag((0, 0, G), field_in_body(yaw)))
    roll, pitch, y = deg(f.euler())
    assert y == pytest.approx(yaw, abs=0.01)
    assert roll == pytest.approx(0, abs=0.01) and pitch == pytest.approx(0, abs=0.01)


def test_sign_conventions():
    th = math.radians(20)
    f = Madgwick()
    f.reset(quat_from_accel_mag((G * math.sin(th), 0, G * math.cos(th))))
    assert deg(f.euler())[1] == pytest.approx(20, abs=0.01)         # nose up -> pitch +
    f.reset(quat_from_accel_mag((0, G * math.sin(th), G * math.cos(th))))
    assert deg(f.euler())[0] == pytest.approx(20, abs=0.01)         # right side down -> roll +
    f.reset()
    for _ in range(100):                                            # +gz for 1 s at 90 deg/s
        f.update_imu((0, 0, math.radians(90)), (0, 0, G), 0.01)
    assert deg(f.euler())[2] == pytest.approx(90, abs=0.5)          # counter-clockwise -> yaw +


def test_magnetometer_pulls_yaw_to_the_truth():
    f = Madgwick(beta=0.5)
    for _ in range(3000):
        f.update((0, 0, 0), (0, 0, G), field_in_body(60), 0.01)
    assert deg(f.euler())[2] == pytest.approx(60, abs=1.0)


def test_consistent_measurements_do_not_move_the_estimate():
    f = Madgwick(beta=0.1)
    f.reset(quat_from_accel_mag((0, 0, G), field_in_body(-75)))
    for _ in range(500):
        f.update((0, 0, 0), (0, 0, G), field_in_body(-75), 0.01)
    assert deg(f.euler())[2] == pytest.approx(-75, abs=0.2)


def test_axis_map():
    assert _parse_axis_map(('x', 'y', 'z')) == [(0, 1.0), (1, 1.0), (2, 1.0)]
    assert _parse_axis_map(('y', '-x', 'z')) == [(1, 1.0), (0, -1.0), (2, 1.0)]
    with pytest.raises(ValueError):
        _parse_axis_map(('x', 'x', 'z'))


class FakeDriver:
    chip = 'fake'
    has_mag = True

    def __init__(self):
        self.yaw = 0.0
        self.bias = (0.01, -0.02, 0.015)
        self.hard_iron = (12.0, -7.0, 3.0)

    def read(self):
        m = field_in_body(self.yaw)
        mag = tuple(a + b for a, b in zip(m, self.hard_iron))
        return (0.0, 0.0, G), self.bias, mag, 30.0


def _imu(tmp_path, drv):
    conf = {'axis_map': ('x', 'y', 'z'), 'madgwick_beta': 0.04, 'mag_tolerance': 0.25,
            'calibration_file': str(tmp_path / 'imu.json')}
    return IMU(drv, conf=conf, heading_source='auto')


def test_startup_measures_gyro_bias_and_mag_calibration_recovers_hard_iron(tmp_path):
    drv = FakeDriver()
    imu = _imu(tmp_path, drv)
    t = 0.0
    for _ in range(120):
        t += 0.01
        imu.update(t)
    assert imu.ready
    assert imu.cal['gyro_bias'] == pytest.approx(list(drv.bias), abs=1e-6)
    assert imu.heading_uses_mag is False                 # not calibrated yet -> gyro only

    samples = []
    for yaw in np.linspace(-180, 180, 400):
        drv.yaw = yaw
        samples.append(drv.read()[2])
    drv.yaw = 30.0                                       # the robot ends the calibration at 30 deg
    for _ in range(5):
        t += 0.01
        imu.update(t)
    res = imu.calibrate_mag_from(samples)
    assert res['ok'], res
    assert res['offset_ut'][0] == pytest.approx(12.0, abs=0.5)
    assert res['offset_ut'][1] == pytest.approx(-7.0, abs=0.5)
    assert res['axes_calibrated'] == 'xy'
    assert imu.heading_uses_mag
    assert (tmp_path / 'imu.json').exists()

    for _ in range(50):
        t += 0.01
        imu.update(t)
    assert imu.mag_ok
    assert imu.yaw == pytest.approx(30.0, abs=1.0)      # fused filter restarted from the magnetometer
    # calibration survives a restart
    again = _imu(tmp_path, drv)
    assert again.mag_calibrated


def test_disturbed_field_is_rejected(tmp_path):
    drv = FakeDriver()
    imu = _imu(tmp_path, drv)
    samples = []
    for yaw in np.linspace(-180, 180, 400):
        drv.yaw = yaw
        samples.append(drv.read()[2])
    for i in range(120):
        imu.update(i * 0.01)
    imu.calibrate_mag_from(samples)
    drv.yaw = 0.0
    imu.update(1.99)
    assert imu.mag_ok
    drv.hard_iron = (12.0 + 30.0, -7.0, 3.0)             # a fridge next to the robot
    imu.update(2.0)
    assert not imu.mag_ok
