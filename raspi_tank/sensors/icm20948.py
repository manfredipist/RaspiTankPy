"""Register-level driver for the InvenSense ICM-20948, and the chip detection at the IMU address.

The ICM-20948 is the successor of the MPU-9250 (accelerometer + gyroscope + AK09916
magnetometer) and sits at the same address (0x68, 0x69 with AD0 high), but its registers are
different: they are split into banks selected by REG_BANK_SEL, WHO_AM_I is register 0x00 of
bank 0 (0xEA), and the data registers are elsewhere. Same interface as MPU9250: read() returns
accel m/s^2, gyro rad/s, mag uT (in the accelerometer axes) or None, temperature degC.
"""
import logging
import math
import struct
import time

from raspi_tank.sensors.mpu9250 import CHIPS, GRAVITY, MPU9250, _Registers, _default_device_factory

log = logging.getLogger('ICM20948')

ICM_WHO_AM_I_VALUE = 0xEA

# bank 0
WHO_AM_I = 0x00
USER_CTRL = 0x03
PWR_MGMT_1 = 0x06
PWR_MGMT_2 = 0x07
INT_PIN_CFG = 0x0F
ACCEL_XOUT_H = 0x2D          # accel X/Y/Z, gyro X/Y/Z, temperature: 14 bytes big-endian
REG_BANK_SEL = 0x7F
# bank 2
GYRO_SMPLRT_DIV = 0x00
GYRO_CONFIG_1 = 0x01
ACCEL_SMPLRT_DIV_1 = 0x10
ACCEL_SMPLRT_DIV_2 = 0x11
ACCEL_CONFIG = 0x14

# AK09916 magnetometer (on our bus through the bypass)
AK09916_ADDRESS = 0x0C
AK_WIA2 = 0x01               # 0x09
AK_ST1 = 0x10                # ST1, HXL..HZH (little-endian), TMPS, ST2: 9 bytes
AK_CNTL2 = 0x31
AK_CNTL3 = 0x32
AK_MODE_POWER_DOWN = 0x00
AK_MODE_CONT_100HZ = 0x08
AK_UT_PER_LSB = 0.15

_ACCEL_FS = {2: 0, 4: 1, 8: 2, 16: 3}
_GYRO_FS = {250: 0, 500: 1, 1000: 2, 2000: 3}
INTERNAL_RATE_HZ = 1125.0


class AK09916:
    def __init__(self, i2c, device_factory=_default_device_factory):
        self.reg = _Registers(device_factory(i2c, AK09916_ADDRESS))
        wia = self.reg.read_u8(AK_WIA2)
        if wia != 0x09:
            raise RuntimeError('AK09916 not found (WIA2=0x%02x)' % wia)
        self.reg.write(AK_CNTL3, 0x01)                 # soft reset
        time.sleep(0.01)
        self.reg.write(AK_CNTL2, AK_MODE_CONT_100HZ)
        time.sleep(0.01)
        self.last = None
        log.info('AK09916 magnetometer ready')

    def read(self):
        """Return the latest field in uT, in accelerometer axes, or None if nothing new."""
        # reading ST2 (last byte) releases the data registers for the next measurement
        st1, hx, hy, hz, _tmps, st2 = struct.unpack('<B3hBB', self.reg.read(AK_ST1, 9))
        if not (st1 & 0x01):
            return None
        if st2 & 0x08:   # magnetic sensor overflow
            return None
        # AK09916 axes: X like the accelerometer, Y and Z opposite (ICM-20948 datasheet)
        self.last = (hx * AK_UT_PER_LSB, -hy * AK_UT_PER_LSB, -hz * AK_UT_PER_LSB)
        return self.last

    def close(self):
        try:
            self.reg.write(AK_CNTL2, AK_MODE_POWER_DOWN)
        except Exception:
            pass


class ICM20948:
    chip = 'ICM-20948'

    def __init__(self, i2c, address=0x68, accel_range_g=4, gyro_range_dps=500,
                 dlpf=3, sample_rate_hz=200, device_factory=_default_device_factory):
        self.reg = _Registers(device_factory(i2c, address))
        self._bank = None
        self._select_bank(0)
        who = self.reg.read_u8(WHO_AM_I)
        if who != ICM_WHO_AM_I_VALUE:
            raise RuntimeError('ICM-20948 not found (WHO_AM_I=0x%02x)' % who)

        self.reg.write(PWR_MGMT_1, 0x80)       # device reset (the bank goes back to 0)
        time.sleep(0.1)
        self._bank = None
        self._select_bank(0)
        self.reg.write(PWR_MGMT_1, 0x01)       # wake up, best available clock
        time.sleep(0.05)
        self.reg.write(PWR_MGMT_2, 0x00)       # all accel and gyro axes on

        div = max(0, min(255, int(INTERNAL_RATE_HZ / sample_rate_hz) - 1))   # at least the rate asked
        self._select_bank(2)
        # DLPF on (FCHOICE = 1); dlpf=3 -> about 51 Hz for both, like the MPU driver's 41-45 Hz
        self.reg.write(GYRO_SMPLRT_DIV, div)
        self.reg.write(GYRO_CONFIG_1, ((dlpf & 0x07) << 3) | (_GYRO_FS[gyro_range_dps] << 1) | 0x01)
        self.reg.write(ACCEL_SMPLRT_DIV_1, div >> 8)
        self.reg.write(ACCEL_SMPLRT_DIV_2, div & 0xFF)
        self.reg.write(ACCEL_CONFIG, ((dlpf & 0x07) << 3) | (_ACCEL_FS[accel_range_g] << 1) | 0x01)
        self._select_bank(0)
        self.reg.write(USER_CTRL, 0x00)        # internal I2C master off ...
        self.reg.write(INT_PIN_CFG, 0x02)      # ... and bypass on, so the AK09916 is on our bus
        time.sleep(0.01)

        self._accel_scale = GRAVITY * accel_range_g / 32768.0
        self._gyro_scale = math.radians(gyro_range_dps / 32768.0)

        self.mag = None
        try:
            self.mag = AK09916(i2c, device_factory)
        except Exception as e:
            log.warning('%s: no magnetometer (%s). Yaw will drift without it.', self.chip, e)
        log.info('%s ready (accel +-%dg, gyro +-%d dps, %.0f Hz, mag=%s)', self.chip, accel_range_g,
                 gyro_range_dps, INTERNAL_RATE_HZ / (div + 1), self.mag is not None)

    def _select_bank(self, bank):
        if bank != self._bank:
            self.reg.write(REG_BANK_SEL, bank << 4)
            self._bank = bank

    @property
    def has_mag(self):
        return self.mag is not None

    def read(self):
        """Return (accel, gyro, mag_or_None, temperature)."""
        ax, ay, az, gx, gy, gz, t = struct.unpack('>7h', self.reg.read(ACCEL_XOUT_H, 14))
        accel = (ax * self._accel_scale, ay * self._accel_scale, az * self._accel_scale)
        gyro = (gx * self._gyro_scale, gy * self._gyro_scale, gz * self._gyro_scale)
        temp = t / 333.87 + 21.0
        mag = self.mag.read() if self.mag is not None else None
        return accel, gyro, mag, temp

    def close(self):
        if self.mag is not None:
            self.mag.close()


def open_imu(i2c, address=0x68, device_factory=_default_device_factory, **kwargs):
    """The driver for the chip that answers at the address: MPU-6050/6500/9250/9255 or ICM-20948.

    The MPU family is recognised first by its WHO_AM_I (register 0x75): on an MPU register 0x00
    holds factory trim data, which could equal 0xEA by chance."""
    reg = _Registers(device_factory(i2c, address))
    if reg.read_u8(0x75) not in CHIPS:
        reg.write(REG_BANK_SEL, 0x00)  # not an MPU: select bank 0 (a previous run may have left 2)
        if reg.read_u8(WHO_AM_I) == ICM_WHO_AM_I_VALUE:
            return ICM20948(i2c, address, device_factory=device_factory, **kwargs)
    return MPU9250(i2c, address, device_factory=device_factory, **kwargs)
