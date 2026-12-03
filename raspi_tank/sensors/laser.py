"""VL53L1X time-of-flight distance sensor (hardware-optional).

poll() is non-blocking: it returns True when a new measurement has been read. A missing or
failed sensor reports distance None (never invented values).
"""
import logging
import time

log = logging.getLogger('Laser')

try:
    import adafruit_vl53l1x
    HAS_VL53 = True
except Exception:
    HAS_VL53 = False

INIT_TIMEOUT_S = 1.0     # the first measurement takes 50-100 ms: silent for 1 s means broken


def with_init_timeout(driver_cls, timeout_s=INIT_TIMEOUT_S):
    """The Adafruit driver waits forever for the first measurement during init
    (while not self.data_ready). A sensor that answers on the bus but never measures (loose
    wire, brown-out) would hang the whole server at start. This subclass gives up instead."""

    class Timed(driver_cls):
        _init_deadline = None

        @property
        def data_ready(self):
            ready = super().data_ready
            if not ready and self._init_deadline is not None and time.monotonic() > self._init_deadline:
                raise TimeoutError('nessuna misura entro %.1f s dall\'avvio' % timeout_s)
            return ready

        def _sensor_init(self):
            self._init_deadline = time.monotonic() + timeout_s
            try:
                super()._sensor_init()
            finally:
                self._init_deadline = None

    Timed.__name__ = driver_cls.__name__
    return Timed


VL53L1X = with_init_timeout(adafruit_vl53l1x.VL53L1X) if HAS_VL53 else None


class Laser:
    def __init__(self, i2c=None, name='laser', distance_mode=2, timing_budget_ms=50):
        self.name = name
        self.vl = None
        self.distance = None          # cm, None when no valid target
        self.timestamp = None         # time.monotonic() of the last measurement
        self.ok = False
        if HAS_VL53 and i2c is not None:
            try:
                self.vl = VL53L1X(i2c)
                self.vl.distance_mode = distance_mode
                self.vl.timing_budget = timing_budget_ms
                self.vl.start_ranging()
                self.ok = True
                log.info('%s: VL53L1X started (mode %d, %d ms)', name, distance_mode, timing_budget_ms)
            except Exception as e:
                log.error('%s: VL53L1X init failed: %s', name, e)
                self.vl = None
        else:
            log.warning('%s: VL53L1X not available', name)

    @property
    def range_m(self):
        return self.distance / 100.0 if self.distance is not None else None

    def poll(self):
        if self.vl is None:
            return False
        try:
            if not self.vl.data_ready:
                return False
            d = self.vl.distance          # None when the range status is not valid
            self.vl.clear_interrupt()
            self.distance = d if d else None
            self.timestamp = time.monotonic()
            return True
        except Exception as e:
            log.warning('%s: read error: %s', self.name, e)
            return False

    def getMeasurement(self):
        """Backward compatible: poll and return the last distance in cm."""
        self.poll()
        return self.distance

    def stop(self):
        if self.vl is not None:
            try:
                self.vl.stop_ranging()
                log.info('%s: VL53L1X stopped', self.name)
            except Exception as e:
                log.warning('%s: error stopping VL53L1X: %s', self.name, e)
