"""Register-level driver for the InvenSense MPU-9250 / MPU-9255.

The MPU-9250 is an MPU-6500 (accelerometer + gyroscope) with an AK8963 magnetometer in the
same package. With the I2C bypass enabled the AK8963 answers at 0x0C on the same bus (or on
the same TCA9548A channel). The driver also accepts an MPU-6500 or MPU-6050: it then works
without magnetometer.

Units returned by read(): accel m/s^2, gyro rad/s, mag uT (already rotated into the
accelerometer axes), temperature degC.
"""
import logging
import math
import struct
import time

log = logging.getLogger('MPU9250')

# MPU-6500 / MPU-9250 registers
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_CONFIG2 = 0x1D
INT_PIN_CFG = 0x37
ACCEL_XOUT_H = 0x3B
USER_CTRL = 0x6A
PWR_MGMT_1 = 0x6B
PWR_MGMT_2 = 0x6C
WHO_AM_I = 0x75

CHIPS = {0x71: 'MPU-9250', 0x73: 'MPU-9255', 0x70: 'MPU-6500', 0x68: 'MPU-6050', 0x72: 'MPU-6000'}

# AK8963 registers
AK8963_ADDRESS = 0x0C
AK_WIA = 0x00
AK_ST1 = 0x02
AK_CNTL1 = 0x0A
AK_CNTL2 = 0x0B
AK_ASAX = 0x10
AK_MODE_POWER_DOWN = 0x00
AK_MODE_FUSE_ROM = 0x0F
AK_MODE_CONT2_16BIT = 0x16   # continuous measurement mode 2 (100 Hz), 16-bit output
AK_UT_PER_LSB = 0.15         # 16-bit mode sensitivity

GRAVITY = 9.80665
_ACCEL_FS = {2: 0, 4: 1, 8: 2, 16: 3}
_GYRO_FS = {250: 0, 500: 1, 1000: 2, 2000: 3}


def _default_device_factory(i2c, address):
    from adafruit_bus_device.i2c_device import I2CDevice
    return I2CDevice(i2c, address)


class _Registers:
    """Small helper around an adafruit_bus_device.I2CDevice-like object."""

    def __init__(self, device):
        self.dev = device
        self._one = bytearray(1)

    def write(self, reg, value):
        with self.dev as d:
            d.write(bytes([reg, value & 0xFF]))

    def read(self, reg, n):
        buf = bytearray(n)
        with self.dev as d:
            d.write_then_readinto(bytes([reg]), buf)
        return buf

    def read_u8(self, reg):
        return self.read(reg, 1)[0]


class AK8963:
    def __init__(self, i2c, device_factory=_default_device_factory):
        self.reg = _Registers(device_factory(i2c, AK8963_ADDRESS))
        wia = self.reg.read_u8(AK_WIA)
        if wia != 0x48:
            raise RuntimeError('AK8963 not found (WIA=0x%02x)' % wia)
        self.reg.write(AK_CNTL1, AK_MODE_POWER_DOWN)
        time.sleep(0.01)
        self.reg.write(AK_CNTL1, AK_MODE_FUSE_ROM)
        time.sleep(0.01)
        asa = self.reg.read(AK_ASAX, 3)
        # Datasheet: Hadj = H * ((ASA - 128) * 0.5 / 128 + 1)
        self.adjust = tuple((a - 128) / 256.0 + 1.0 for a in asa)
        self.reg.write(AK_CNTL1, AK_MODE_POWER_DOWN)
        time.sleep(0.01)
        self.reg.write(AK_CNTL1, AK_MODE_CONT2_16BIT)
        time.sleep(0.01)
        self.last = None
        log.info('AK8963 magnetometer ready (ASA=%s)', ', '.join('%.3f' % a for a in self.adjust))

    def read(self):
        """Return the latest field in uT, in accelerometer axes, or None if nothing new."""
        # ST1, HXL..HZH, ST2 in one burst; reading ST2 releases the data registers.
        st1, hx, hy, hz, st2 = struct.unpack('<B3hB', self.reg.read(AK_ST1, 8))
        if not (st1 & 0x01):
            return None
        if st2 & 0x08:   # magnetic sensor overflow
            return None
        mx = hx * AK_UT_PER_LSB * self.adjust[0]
        my = hy * AK_UT_PER_LSB * self.adjust[1]
        mz = hz * AK_UT_PER_LSB * self.adjust[2]
        # AK8963 axes differ from the accel/gyro axes: X_acc = Y_mag, Y_acc = X_mag, Z_acc = -Z_mag
        self.last = (my, mx, -mz)
        return self.last

    def close(self):
        try:
            self.reg.write(AK_CNTL1, AK_MODE_POWER_DOWN)
        except Exception:
            pass


class MPU9250:
    def __init__(self, i2c, address=0x68, accel_range_g=4, gyro_range_dps=500,
                 dlpf=3, sample_rate_hz=200, device_factory=_default_device_factory):
        self.reg = _Registers(device_factory(i2c, address))
        who = self.reg.read_u8(WHO_AM_I)
        self.chip = CHIPS.get(who, 'unknown (WHO_AM_I=0x%02x)' % who)
        self._is_6050 = who in (0x68, 0x72)

        self.reg.write(PWR_MGMT_1, 0x80)       # device reset
        time.sleep(0.1)
        self.reg.write(PWR_MGMT_1, 0x01)       # wake up, PLL clock
        time.sleep(0.05)
        self.reg.write(PWR_MGMT_2, 0x00)       # all axes on
        self.reg.write(CONFIG, dlpf & 0x07)    # gyro DLPF 41 Hz with dlpf=3
        self.reg.write(SMPLRT_DIV, max(0, int(1000 / sample_rate_hz) - 1))
        self.reg.write(GYRO_CONFIG, _GYRO_FS[gyro_range_dps] << 3)
        self.reg.write(ACCEL_CONFIG, _ACCEL_FS[accel_range_g] << 3)
        if not self._is_6050:
            self.reg.write(ACCEL_CONFIG2, 0x03)  # accel DLPF 44.8 Hz
        self.reg.write(USER_CTRL, 0x00)        # internal I2C master off ...
        self.reg.write(INT_PIN_CFG, 0x02)      # ... and bypass on, so the AK8963 is on our bus
        time.sleep(0.01)

        self._accel_scale = GRAVITY * accel_range_g / 32768.0
        self._gyro_scale = math.radians(gyro_range_dps / 32768.0)

        self.mag = None
        try:
            self.mag = AK8963(i2c, device_factory)
        except Exception as e:
            log.warning('%s: no magnetometer (%s). Yaw will drift without it.', self.chip, e)
        log.info('%s ready (accel +-%dg, gyro +-%d dps, mag=%s)',
                 self.chip, accel_range_g, gyro_range_dps, self.mag is not None)

    @property
    def has_mag(self):
        return self.mag is not None

    def read(self):
        """Return (accel, gyro, mag_or_None, temperature)."""
        ax, ay, az, t, gx, gy, gz = struct.unpack('>7h', self.reg.read(ACCEL_XOUT_H, 14))
        accel = (ax * self._accel_scale, ay * self._accel_scale, az * self._accel_scale)
        gyro = (gx * self._gyro_scale, gy * self._gyro_scale, gz * self._gyro_scale)
        temp = t / 340.0 + 36.53 if self._is_6050 else t / 333.87 + 21.0
        mag = self.mag.read() if self.mag is not None else None
        return accel, gyro, mag, temp

    def close(self):
        if self.mag is not None:
            self.mag.close()
