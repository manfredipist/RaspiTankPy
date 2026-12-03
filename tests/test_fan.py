import pytest

from raspi_tank.fan import Fan

CONF = {'gpio': 14, 'active_high': True, 'mode': 'auto', 'on_c': 60.0, 'off_c': 50.0}


class FakeGPIO:
    BCM, OUT = 'BCM', 'OUT'

    def __init__(self):
        self.levels = {}

    def setwarnings(self, flag):
        pass

    def setmode(self, mode):
        pass

    def setup(self, pin, mode, initial=0):
        self.levels[pin] = initial

    def output(self, pin, level):
        self.levels[pin] = level


def fan(conf=CONF, temp=None):
    f = Fan(dict(conf), temp_fn=lambda: temp, use_gpio=False)
    f._gpio = FakeGPIO()
    return f


def test_auto_switches_with_hysteresis():
    f = fan()
    for t, expected in [(45, False), (55, False), (61, True), (55, True), (50, False), (59, False)]:
        f.update(t)
        assert f.on is expected, t
        assert f._gpio.levels[14] == (1 if expected else 0)


def test_manual_modes_override_the_temperature():
    f = fan()
    f.set_mode('on')
    f.update(30)
    assert f.on and f._gpio.levels[14] == 1
    f.set_mode('off')
    f.update(80)
    assert not f.on and f._gpio.levels[14] == 0
    with pytest.raises(ValueError):
        f.set_mode('turbo')


def test_active_low_wiring_and_stop():
    f = fan(dict(CONF, active_high=False, mode='on'))
    f.update(40)
    assert f.on and f._gpio.levels[14] == 0          # low = on with this wiring
    f.stop()
    assert not f.on and f._gpio.levels[14] == 1


def test_unknown_temperature_keeps_the_state_in_auto():
    f = fan()
    f.update(70)
    assert f.on
    f.update(None)                                    # no reading (e.g. not a Raspberry): unchanged
    assert f.on
    assert f.snapshot() == {'mode': 'auto', 'on': True, 'gpio': 14, 'on_c': 60.0, 'off_c': 50.0}
