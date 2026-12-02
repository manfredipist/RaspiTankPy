import math
import struct

import pytest

from raspi_tank.sensors import mpu9250 as M


class FakeBus:
    """Register maps of the devices on one I2C bus (or one TCA9548A channel)."""

    def __init__(self, devices):
        self.devices = devices            # address -> dict(register -> byte)
        self.writes = []                  # (address, register, value)

    def factory(self, i2c, address):
        if address not in self.devices:
            raise ValueError('No I2C device at address: 0x%x' % address)
        return FakeDevice(self, address)


class FakeDevice:
    def __init__(self, bus, address):
        self.bus, self.address = bus, address

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def write(self, buf):
        reg, value = buf[0], buf[1]
        self.bus.writes.append((self.address, reg, value))
        self.bus.devices[self.address][reg] = value

    def write_then_readinto(self, out, into):
        regs = self.bus.devices[self.address]
        start = out[0]
        for i in range(len(into)):
            into[i] = regs.get(start + i, 0)


def _put(regs, start, fmt, *values):
    for i, b in enumerate(struct.pack(fmt, *values)):
        regs[start + i] = b


def make_bus(who=0x71, with_mag=True, asa=(128, 128, 128)):
    mpu = {M.WHO_AM_I: who}
    devices = {0x68: mpu}
    if with_mag:
        ak = {M.AK_WIA: 0x48, M.AK_ASAX: asa[0], M.AK_ASAX + 1: asa[1], M.AK_ASAX + 2: asa[2]}
        devices[M.AK8963_ADDRESS] = ak
    return FakeBus(devices)


def test_init_enables_bypass_and_continuous_magnetometer():
    bus = make_bus()
    imu = M.MPU9250(None, device_factory=bus.factory)
    assert imu.chip == 'MPU-9250'
    assert imu.has_mag
    assert (0x68, M.INT_PIN_CFG, 0x02) in bus.writes
    assert (0x68, M.GYRO_CONFIG, 1 << 3) in bus.writes          # +-500 dps
    assert (0x68, M.ACCEL_CONFIG, 1 << 3) in bus.writes         # +-4 g
    assert bus.writes[-1] == (M.AK8963_ADDRESS, M.AK_CNTL1, M.AK_MODE_CONT2_16BIT)
    # bypass must be enabled before the magnetometer is touched
    first_ak = next(i for i, w in enumerate(bus.writes) if w[0] == M.AK8963_ADDRESS)
    bypass = bus.writes.index((0x68, M.INT_PIN_CFG, 0x02))
    assert bypass < first_ak


def test_read_scales_and_aligns_magnetometer_axes():
    bus = make_bus(asa=(128 + 64, 128, 128))                   # x sensitivity adjustment 1.25
    imu = M.MPU9250(None, device_factory=bus.factory)
    regs = bus.devices[0x68]
    _put(regs, M.ACCEL_XOUT_H, '>7h', 8192, 0, -8192, 0, int(65.536 * 90), 0, 0)
    ak = bus.devices[M.AK8963_ADDRESS]
    _put(ak, M.AK_ST1, '<B3hB', 0x01, 100, 200, 300, 0x00)

    accel, gyro, mag, temp = imu.read()
    assert accel == pytest.approx((9.80665, 0.0, -9.80665), rel=1e-4)
    assert gyro[0] == pytest.approx(math.radians(90), rel=1e-3)
    assert temp == pytest.approx(21.0)
    # (X_acc, Y_acc, Z_acc) = (Y_mag, X_mag, -Z_mag), 0.15 uT/LSB, ASA applied to the mag x axis
    assert mag == pytest.approx((200 * 0.15, 100 * 0.15 * 1.25, -300 * 0.15))


def test_magnetometer_not_ready_or_overflow_returns_none():
    bus = make_bus()
    imu = M.MPU9250(None, device_factory=bus.factory)
    ak = bus.devices[M.AK8963_ADDRESS]
    _put(ak, M.AK_ST1, '<B3hB', 0x00, 1, 2, 3, 0x00)
    assert imu.read()[2] is None
    _put(ak, M.AK_ST1, '<B3hB', 0x01, 1, 2, 3, 0x08)
    assert imu.read()[2] is None


def test_mpu6500_without_magnetometer_still_works():
    bus = make_bus(who=0x70, with_mag=False)
    imu = M.MPU9250(None, device_factory=bus.factory)
    assert imu.chip == 'MPU-6500'
    assert not imu.has_mag
    assert imu.read()[2] is None


def test_mpu6050_temperature_formula():
    bus = make_bus(who=0x68, with_mag=False)
    imu = M.MPU9250(None, device_factory=bus.factory)
    _put(bus.devices[0x68], M.ACCEL_XOUT_H, '>7h', 0, 0, 0, 340, 0, 0, 0)
    assert imu.read()[3] == pytest.approx(37.53)
