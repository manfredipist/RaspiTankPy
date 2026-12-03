"""SensorHub: the only thread that touches the I2C bus.

It reads the IMU at imu.rate_hz and checks the lasers for new measurements, then notifies the
listeners (pose estimator, mapper) from the same thread, so every laser reading is paired with
the orientation measured at the same instant.
"""
import logging
import time

from raspi_tank.config import imu as imu_conf, lasers as lasers_conf
from raspi_tank.sensors.imu import IMU, NullIMUDriver
from raspi_tank.sensors.laser import Laser

log = logging.getLogger('SensorHub')


class SensorHub:
    def __init__(self, imu, lasers, rate_hz=None, laser_every=2):
        self.imu = imu
        self.lasers = lasers
        self.rate_hz = rate_hz or imu_conf.get('rate_hz', 100)
        self.laser_every = laser_every
        self.still_fn = lambda: False       # motors off for a while (set by Robot)
        self.motors_fn = lambda: False      # motors running right now (set by Robot)
        self._listeners = []
        self._stopped = False
        self._last_update = time.monotonic()
        self.loop_hz = 0.0
        self._errors = 0

    # backward compatible attribute access: hub.front.distance etc.
    @property
    def front(self):
        return self.lasers.get('front')

    @property
    def left(self):
        return self.lasers.get('left')

    @property
    def right(self):
        return self.lasers.get('right')

    def add_listener(self, fn):
        """fn(kind, t, data): kind 'imu' (data None) or 'laser' (data = (name, range_m or None))."""
        self._listeners.append(fn)

    def _emit(self, kind, t, data):
        for fn in self._listeners:
            try:
                fn(kind, t, data)
            except Exception:
                self._errors += 1
                if self._errors % 100 == 1:
                    log.exception('Sensor listener failed')

    def last_update_time(self):
        return self._last_update

    def run(self):
        log.info('Sensor loop started at %d Hz', self.rate_hz)
        period = 1.0 / self.rate_hz
        next_t = time.monotonic()
        i = 0
        count, t_rate = 0, next_t
        while not self._stopped:
            now = time.monotonic()
            try:
                self.imu.update(now, still=self.still_fn(), motors_on=self.motors_fn())
                self._emit('imu', now, None)
                if i % self.laser_every == 0:
                    for name, laser in self.lasers.items():
                        if laser.poll():
                            self._emit('laser', laser.timestamp or now, (name, laser.range_m))
                self._last_update = now
            except Exception:
                log.exception('Sensor loop error')
                time.sleep(0.1)
            i += 1
            count += 1
            if now - t_rate >= 1.0:
                self.loop_hz = count / (now - t_rate)
                count, t_rate = 0, now
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.1:
                next_t = time.monotonic()   # fell behind (slow bus): resynchronise
        log.info('Sensor loop stopped')

    def stop(self):
        self._stopped = True
        for laser in self.lasers.values():
            laser.stop()
        self.imu.close()


def build_hardware_sensors():
    """Create the real sensors behind the TCA9548A. Missing devices degrade gracefully."""
    tca = None
    try:
        import board
        from raspi_tank.sensors.mux import TCA9548A
        tca = TCA9548A(board.I2C())
        log.info('TCA9548A multiplexer found')
    except Exception as e:
        log.error('I2C multiplexer not answering (sensor board powered? SDA/SCL wires?): %s', e)

    lasers = {}
    for name in ('front', 'left', 'right'):
        ch = lasers_conf['channels'][name]
        lasers[name] = Laser(tca[ch] if tca else None, name=name,
                             distance_mode=lasers_conf['distance_mode'],
                             timing_budget_ms=lasers_conf['timing_budget_ms'])

    driver = None
    if tca is not None:
        try:
            from raspi_tank.sensors.icm20948 import open_imu      # MPU-9250 family or ICM-20948
            driver = open_imu(tca[imu_conf['channel']], address=imu_conf['address'],
                              accel_range_g=imu_conf['accel_range_g'],
                              gyro_range_dps=imu_conf['gyro_range_dps'],
                              sample_rate_hz=200)
        except Exception as e:
            log.error('IMU not available on channel %d: %s', imu_conf['channel'], e)
    imu = IMU(driver or NullIMUDriver())
    return imu, lasers
