"""Cooling fan on a GPIO, through a transistor: on, off, or automatic by CPU temperature.

In 'auto' the fan starts above on_c and stops below off_c: the gap between the two keeps it
from switching on and off every few seconds around one temperature.
"""
import logging
import threading

from raspi_tank.config import fan as fan_conf

log = logging.getLogger('Fan')

MODES = ('auto', 'on', 'off')


def _gpio_module():
    try:
        import RPi.GPIO as GPIO
        return GPIO
    except Exception:
        return None


class Fan:
    def __init__(self, conf=fan_conf, temp_fn=None, use_gpio=True):
        self.pin = conf['gpio']
        self.active_high = conf.get('active_high', True)
        self.on_c = float(conf['on_c'])
        self.off_c = float(conf['off_c'])
        self.interval = conf.get('interval_s', 2.0)
        self.temp_fn = temp_fn
        self.mode = conf.get('mode', 'auto') if conf.get('mode', 'auto') in MODES else 'auto'
        self.on = False
        self.temp = None
        self._lock = threading.Lock()
        self._stopped = threading.Event()
        self._gpio = _gpio_module() if use_gpio else None
        if self._gpio is not None:
            try:
                self._gpio.setwarnings(False)
                self._gpio.setmode(self._gpio.BCM)
                self._gpio.setup(self.pin, self._gpio.OUT, initial=self._level(False))
            except Exception as e:
                log.error('GPIO %d not usable for the fan: %s', self.pin, e)
                self._gpio = None
        log.info('Fan on GPIO %d (%s, mode %s, auto: on >= %.0f C, off <= %.0f C)', self.pin,
                 'real' if self._gpio else 'simulated', self.mode, self.on_c, self.off_c)
        self.update()

    def _level(self, on):
        return 1 if on == self.active_high else 0

    def _decide(self, temp):
        if self.mode == 'on':
            return True
        if self.mode == 'off':
            return False
        if temp is None:
            return self.on              # temperature unknown: keep what it is doing
        if temp >= self.on_c:
            return True
        if temp <= self.off_c:
            return False
        return self.on

    def _apply(self, on):
        if self._gpio is not None:
            self._gpio.output(self.pin, self._level(on))
        if on != self.on:
            log.info('Fan %s (mode %s, CPU %s C)', 'on' if on else 'off', self.mode, self.temp)
        self.on = on

    def update(self, temp=None):
        """Read the temperature (unless given) and switch the fan as the mode says."""
        if temp is None and self.temp_fn is not None:
            temp = self.temp_fn()
        with self._lock:
            self.temp = temp
            self._apply(self._decide(temp))

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError('modalità ventola sconosciuta: %s (auto, on, off)' % mode)
        with self._lock:
            self.mode = mode
        self.update()

    def run(self):
        while not self._stopped.wait(self.interval):
            try:
                self.update()
            except Exception:
                log.exception('Fan update failed')

    def stop(self):
        """Fan off. The pin stays an output driven low: released (an input) it could float and
        leave the transistor half on."""
        self._stopped.set()
        with self._lock:
            try:
                self._apply(False)
            except Exception as e:
                log.warning('Cannot switch the fan off: %s', e)

    def snapshot(self):
        with self._lock:
            return {'mode': self.mode, 'on': self.on, 'gpio': self.pin,
                    'on_c': self.on_c, 'off_c': self.off_c}
