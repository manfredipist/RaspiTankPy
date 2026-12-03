import time

import pytest

from raspi_tank.sensors.laser import with_init_timeout


class FakeVL53L1X:
    """Same init wait as adafruit_vl53l1x.VL53L1X._sensor_init."""
    measures = False

    def __init__(self):
        self.started = False
        self._sensor_init()

    def _sensor_init(self):
        self.started = True
        while not self.data_ready:
            time.sleep(0.01)

    @property
    def data_ready(self):
        return self.measures


def test_a_sensor_that_never_measures_does_not_hang_the_start():
    t0 = time.monotonic()
    with pytest.raises(TimeoutError):
        with_init_timeout(FakeVL53L1X, timeout_s=0.2)()
    assert time.monotonic() - t0 < 1.0


def test_a_working_sensor_is_unaffected():
    class Working(FakeVL53L1X):
        measures = True

    vl = with_init_timeout(Working, timeout_s=0.2)()
    assert vl.started and vl.data_ready
    time.sleep(0.25)
    assert vl.data_ready            # after init the deadline is gone: no timeout while running
