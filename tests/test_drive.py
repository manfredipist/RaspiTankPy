import time

import pytest

from raspi_tank.drive import DriveController, SpinTask, mix, stop_ranges_cm

CONF = {'loop_hz': 50, 'deadman_timeout_s': 0.4, 'slew_per_s': 100.0, 'default_speed_limit': 1.0}
SAFETY = {'sensor_timeout_s': 1.5, 'front_stop_cm': 25, 'path_half_width_m': 0.12}
# bumper lasers: centre + two turned 30 deg outwards
LASERS = {'fov_deg': 15.0, 'mounts': {'front': (0.10, 0.0, 0.0), 'left': (0.10, 0.05, 30.0),
                                      'right': (0.10, -0.05, -30.0)}}


class FakeMotor:
    def __init__(self):
        self.left = self.right = 0.0

    def drive(self, left, right):
        self.left, self.right = left, right

    def stop(self):
        self.drive(0.0, 0.0)


class FakeLaser:
    def __init__(self, d=None):
        self.distance = d


class FakeHub:
    def __init__(self, front=None, left=None, right=None):
        self.lasers = {'front': FakeLaser(front), 'left': FakeLaser(left), 'right': FakeLaser(right)}
        self.t = time.monotonic()

    def last_update_time(self):
        return self.t


def controller(front=None, left=None, right=None):
    motor, hub = FakeMotor(), FakeHub(front, left, right)
    return DriveController(motor, hub=hub, conf=CONF, safety=SAFETY, lasers=LASERS), motor, hub


def test_mix():
    assert mix(1, 0) == (1, 1)
    assert mix(0, 1) == (-1, 1)             # turn left: right track forward
    assert mix(1, 1) == (0, 1)              # normalised
    assert mix(-1, 0) == (-1, -1)


def test_teleop_and_deadman():
    d, motor, _ = controller()
    d.teleop(0.5, 0.0, 'keyboard')
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (0.5, 0.5)
    d.step(time.monotonic() + 1.0, 0.02)     # no fresh command for 1 s
    assert (motor.left, motor.right) == (0.0, 0.0)


def test_speed_limit():
    d, motor, _ = controller()
    d.set_speed_limit(0.5)
    d.teleop(1.0, 0.0)
    d.step(time.monotonic(), 0.02)
    assert motor.left == pytest.approx(0.5)


def test_obstacle_blocks_forward_but_not_turning_or_reversing():
    d, motor, _ = controller(front=15.0)
    d.teleop(1.0, 0.0)
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (0.0, 0.0) and d.blocked
    d.teleop(0.0, 0.6)
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (pytest.approx(-0.6), pytest.approx(0.6))
    d.teleop(-1.0, 0.0)
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (-1.0, -1.0)


def test_angled_lasers_block_only_obstacles_in_the_path():
    limits = stop_ranges_cm(LASERS['mounts'], LASERS['fov_deg'], SAFETY)
    assert limits['front'] == 25.0
    # the 30 deg lasers reach the edge of the robot's corridor at about 18 cm
    assert limits['left'] == limits['right'] == pytest.approx(18.3, abs=0.1)
    d, motor, hub = controller(right=12.0)          # something at the right corner of the bumper
    d.teleop(1.0, 0.0)
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (0.0, 0.0) and d.blocked_by == 'right'
    hub.lasers['right'].distance = 40.0             # wall off to the side: not in the path
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (1.0, 1.0) and not d.blocked


def test_sideways_lasers_do_not_guard_forward_motion():
    mounts = {'front': (0.10, 0.0, 0.0), 'left': (0.0, 0.07, 90.0)}
    assert stop_ranges_cm(mounts, 15.0, SAFETY) == {'front': 25.0}


def test_stalled_sensors_stop_the_motors():
    d, motor, hub = controller()
    hub.t -= 5.0
    d.teleop(1.0, 0.0)
    d.step(time.monotonic(), 0.02)
    assert (motor.left, motor.right) == (0.0, 0.0)
    assert d.fault


def test_slew_rate_limits_acceleration_but_not_stopping():
    d, motor, _ = controller()
    d.conf = dict(CONF, slew_per_s=4.0)
    d.teleop(1.0, 0.0)
    d.step(time.monotonic(), 0.05)
    assert motor.left == pytest.approx(0.2)
    d.stop()
    d.step(time.monotonic(), 0.05)
    assert motor.left == 0.0


class FakeIMU:
    yaw_gyro = 0.0


def test_spin_task_turns_until_done_and_manual_command_cancels():
    imu = FakeIMU()
    d, motor, _ = controller()
    d.start_task(SpinTask(imu, angle_deg=90, rate_dps=45))
    now = time.monotonic()
    d.step(now, 0.02)
    assert motor.right > 0 > motor.left      # counter-clockwise
    for i in range(20):
        imu.yaw_gyro += 5.0
        d.step(now + 0.1 * (i + 1), 0.1)
    assert d.task is None and d.last_task_result['ok']

    d.start_task(SpinTask(imu, angle_deg=90))
    d.teleop(1.0, 0.0)
    assert d.task is None
    assert d.last_task_result['ok'] is False
