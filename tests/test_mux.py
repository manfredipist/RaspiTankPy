import errno

import pytest

from raspi_tank.sensors.mux import TCA9548A


class FakeBus:
    """Like busio.I2C: one lock; a write to an address nobody answers raises EIO."""

    def __init__(self, present=(0x70,)):
        self.present = set(present)
        self.locked = False
        self.writes = []

    def try_lock(self):
        if self.locked:
            return False
        self.locked = True
        return True

    def unlock(self):
        self.locked = False

    def writeto(self, address, buffer, **kwargs):
        assert self.locked, 'bus used without the lock'
        if address not in self.present:
            raise OSError(errno.EIO, 'Input/output error')
        self.writes.append((address, bytes(buffer)))

    def readfrom_into(self, address, buffer, **kwargs):
        self.writeto(address, b'')


def lock(channel):
    """What adafruit_bus_device.I2CDevice does before every transfer."""
    while not channel.try_lock():
        pass


def test_a_missing_multiplexer_is_reported_not_found():
    bus = FakeBus(present=())
    with pytest.raises(OSError):
        TCA9548A(bus)
    assert not bus.locked


def test_a_channel_is_selected_while_locked_and_released_after():
    bus = FakeBus(present=(0x70, 0x29))
    mux = TCA9548A(bus)
    ch = mux[5]
    lock(ch)
    ch.writeto(0x29, b'\x01')
    ch.unlock()
    assert bus.writes[-3:] == [(0x70, bytes([1 << 5])), (0x29, b'\x01'), (0x70, b'\x00')]
    assert not bus.locked
    with pytest.raises(ValueError):
        ch.writeto(0x70, b'\x00')


def test_a_failing_channel_switch_does_not_keep_the_bus_locked():
    bus = FakeBus()
    mux = TCA9548A(bus)
    bus.present.clear()                    # the multiplexer stops answering (power, loose wire)
    with pytest.raises(OSError):
        lock(mux[5])
    assert not bus.locked                  # before: locked for ever, the next sensor hung
    with pytest.raises(OSError):
        lock(mux[6])                       # fails at once instead of waiting
    assert not bus.locked
