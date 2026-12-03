import math
import struct

import pytest

from raspi_tank.sensors import icm20948 as I
from raspi_tank.sensors.mpu9250 import MPU9250


class FakeBus:
    """Devices on one I2C bus. A banked device (the ICM-20948) keeps one register map per bank,
    selected by writing REG_BANK_SEL like the real chip."""

    def __init__(self, devices, banked=()):
        self.devices = devices            # address -> {register: byte} or {bank: {register: byte}}
        self.banked = set(banked)
        self.bank = {a: 0 for a in banked}
        self.writes = []                  # (address, bank, register, value)

    def factory(self, i2c, address):
        if address not in self.devices:
            raise ValueError('No I2C device at address: 0x%x' % address)
        return FakeDevice(self, address)

    def regs(self, address):
        if address in self.banked:
            return self.devices[address][self.bank[address]]
        return self.devices[address]


class FakeDevice:
    def __init__(self, bus, address):
        self.bus, self.address = bus, address

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def write(self, buf):
        reg, value = buf[0], buf[1]
        bus, a = self.bus, self.address
        if a in bus.banked and reg == I.REG_BANK_SEL:
            bus.bank[a] = value >> 4
        if a in bus.banked and bus.bank[a] == 0 and reg == I.PWR_MGMT_1 and value & 0x80:
            bus.bank[a] = 0                                   # reset
        bus.writes.append((a, bus.bank.get(a), reg, value))
        bus.regs(a)[reg] = value

    def write_then_readinto(self, out, into):
        regs = self.bus.regs(self.address)
        for i in range(len(into)):
            into[i] = regs.get(out[0] + i, 0)


def _put(regs, start, fmt, *values):
    for i, b in enumerate(struct.pack(fmt, *values)):
        regs[start + i] = b


def icm_bus(with_mag=True, start_bank=0):
    icm = {0: {I.WHO_AM_I: 0xEA, 0x75: 0x40}, 1: {}, 2: {}, 3: {}}
    devices = {0x68: icm}
    if with_mag:
        devices[I.AK09916_ADDRESS] = {I.AK_WIA2: 0x09}
    bus = FakeBus(devices, banked=[0x68])
    bus.bank[0x68] = start_bank
    return bus


def test_icm20948_is_detected_and_configured():
    bus = icm_bus(start_bank=2)                         # left in bank 2 by a previous run
    imu = I.open_imu(None, device_factory=bus.factory)
    assert isinstance(imu, I.ICM20948) and imu.chip == 'ICM-20948' and imu.has_mag
    w = bus.writes
    assert (0x68, 2, I.GYRO_CONFIG_1, (3 << 3) | (1 << 1) | 1) in w      # DLPF 3, +-500 dps
    assert (0x68, 2, I.ACCEL_CONFIG, (3 << 3) | (1 << 1) | 1) in w       # DLPF 3, +-4 g
    assert (0x68, 2, I.GYRO_SMPLRT_DIV, 4) in w                          # 1125 / 5 = 225 Hz
    bypass = w.index((0x68, 0, I.INT_PIN_CFG, 0x02))
    first_ak = next(i for i, x in enumerate(w) if x[0] == I.AK09916_ADDRESS)
    assert bypass < first_ak
    assert w[-1] == (I.AK09916_ADDRESS, None, I.AK_CNTL2, I.AK_MODE_CONT_100HZ)
    assert bus.bank[0x68] == 0                          # data registers are in bank 0


def test_icm20948_read_scales_and_aligns_magnetometer_axes():
    bus = icm_bus()
    imu = I.open_imu(None, device_factory=bus.factory)
    regs = bus.devices[0x68][0]
    # accel, gyro, temperature (the ICM order: temperature last)
    _put(regs, I.ACCEL_XOUT_H, '>7h', 8192, 0, -8192, int(65.536 * 90), 0, 0, 334)
    _put(bus.devices[I.AK09916_ADDRESS], I.AK_ST1, '<B3hBB', 0x01, 100, 200, 300, 0, 0x00)
    accel, gyro, mag, temp = imu.read()
    assert accel == pytest.approx((9.80665, 0.0, -9.80665), rel=1e-4)
    assert gyro[0] == pytest.approx(math.radians(90), rel=1e-3)
    assert temp == pytest.approx(22.0, abs=0.01)
    assert mag == pytest.approx((100 * 0.15, -200 * 0.15, -300 * 0.15))   # X, -Y, -Z


def test_icm20948_magnetometer_not_ready_or_overflow_returns_none():
    bus = icm_bus()
    imu = I.open_imu(None, device_factory=bus.factory)
    ak = bus.devices[I.AK09916_ADDRESS]
    _put(ak, I.AK_ST1, '<B3hBB', 0x00, 1, 2, 3, 0, 0x00)
    assert imu.read()[2] is None
    _put(ak, I.AK_ST1, '<B3hBB', 0x01, 1, 2, 3, 0, 0x08)
    assert imu.read()[2] is None


def test_icm20948_without_magnetometer_still_works():
    imu = I.open_imu(None, device_factory=icm_bus(with_mag=False).factory)
    assert not imu.has_mag and imu.read()[2] is None


def test_an_mpu9250_is_still_opened_with_its_driver():
    bus = FakeBus({0x68: {0x75: 0x71, 0x00: 0xEA}, 0x0C: {0x00: 0x48}})   # trim byte equal to 0xEA
    imu = I.open_imu(None, device_factory=bus.factory)
    assert isinstance(imu, MPU9250) and imu.chip == 'MPU-9250'
    assert not any(w[2] == I.REG_BANK_SEL for w in bus.writes)            # no ICM register touched
