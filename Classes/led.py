from machine import Pin, Timer
from Classes.button import ToggleButton

class LED:
    def __init__(self, pin_num, flash_period, colour, button):
        self._pin = Pin(pin_num, Pin.OUT)
        self._timer = Timer(period = flash_period, mode = Timer.PERIODIC, callback=self._flash)
        self._colour = colour
        self._button = button

    def _flash(self, _timer):
        if self._colour == "Yellow":
            if (self._button.on):
                self._pin.toggle()
            else:
                self._pin.off()

    def on(self):
        self._pin.on()

    def off(self):
        self._pin.off()

