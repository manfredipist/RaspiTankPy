"""TCA9548A I2C multiplexer.

Replaces adafruit_tca9548a, which on the robot had two problems:
  * it never checks that the multiplexer answers: with the sensor board unpowered or
    disconnected it still looked "found";
  * when selecting a channel fails, it keeps the I2C bus locked for ever: every other sensor
    then waits for it, and the server never finished starting.

A channel behaves like busio.I2C (try_lock / unlock / readfrom_into / writeto /
writeto_then_readfrom), so the Adafruit drivers and I2CDevice take it as their bus. As in the
Adafruit library, a channel is selected when the bus is locked and deselected when unlocked.
"""
import time

DEFAULT_ADDRESS = 0x70


class TCA9548A:
    def __init__(self, i2c, address=DEFAULT_ADDRESS):
        """Raises OSError when nothing answers at the address."""
        self.i2c = i2c
        self.address = address
        self._channels = {}
        while not i2c.try_lock():
            time.sleep(0)
        try:
            i2c.writeto(address, b'\x00')          # all channels off: a real write, not a probe
        finally:
            i2c.unlock()

    def __getitem__(self, channel):
        if not 0 <= channel <= 7:
            raise IndexError('TCA9548A channel must be 0-7')
        if channel not in self._channels:
            self._channels[channel] = Channel(self, channel)
        return self._channels[channel]


class Channel:
    def __init__(self, mux, channel):
        self.mux = mux
        self.channel = channel
        self._switch = bytes([1 << channel])

    def try_lock(self):
        bus = self.mux.i2c
        if not bus.try_lock():
            return False
        try:
            bus.writeto(self.mux.address, self._switch)
        except BaseException:
            bus.unlock()                 # never leave the bus locked
            raise
        return True

    def unlock(self):
        bus = self.mux.i2c
        try:
            bus.writeto(self.mux.address, b'\x00')
        finally:
            bus.unlock()

    def _check(self, address):
        if address == self.mux.address:
            raise ValueError('device address must differ from the TCA9548A address')

    def readfrom_into(self, address, buffer, **kwargs):
        self._check(address)
        return self.mux.i2c.readfrom_into(address, buffer, **kwargs)

    def writeto(self, address, buffer, **kwargs):
        self._check(address)
        return self.mux.i2c.writeto(address, buffer, **kwargs)

    def writeto_then_readfrom(self, address, buffer_out, buffer_in, **kwargs):
        self._check(address)
        return self.mux.i2c.writeto_then_readfrom(address, buffer_out, buffer_in, **kwargs)
