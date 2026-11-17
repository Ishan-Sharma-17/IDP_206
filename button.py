from machine import Pin, Timer


class ToggleButton:
    """Debounced push button that flips an on/off state once per press.

    The pin is polled from a background timer, so presses are caught even while
    the main code is busy in a loop or a sleep. A press only counts once the pin
    has read the same value for debounce_ms, and only the released -> pressed
    transition toggles the state, so holding the button down toggles exactly once.
    """

    def __init__(self, pin_num, on_change, active_low=True, poll_ms=5, debounce_ms=30):
        pull = Pin.PULL_UP if active_low else Pin.PULL_DOWN
        self._pin = Pin(pin_num, Pin.IN, pull)
        self._active_low = active_low
        self._on_change = on_change
        self._samples_needed = max(1, debounce_ms // poll_ms)
        self._count = 0
        # If the button is already held at boot, wait for a release before counting a press
        self._stable_pressed = self._read()
        self.on = False  # always boot in the off state
        self._timer = Timer(period=poll_ms, mode=Timer.PERIODIC, callback=self._poll)

    def _read(self):
        return self._pin.value() == (0 if self._active_low else 1)

    def _poll(self, _timer):
        print("test 2")
        pressed = self._read()
        if pressed == self._stable_pressed:
            self._count = 0  # bounce or no change: reset the stability counter
            return
        self._count += 1
        if self._count < self._samples_needed:
            return
        # The new level has been stable long enough to accept it
        self._stable_pressed = pressed
        self._count = 0
        if pressed:
            self.on = not self.on
            self._on_change(self.on)
