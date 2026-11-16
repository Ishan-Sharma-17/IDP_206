from machine import Pin, PWM


class Motor:
    _instances = []
    _enabled = False  # every motor stays off until the start button is pressed

    def __init__(self, dirPin, PWMPin):
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self._direction = 0  # forward = 0 reverse = 1
        self._duty = 0  # last requested duty cycle - 0=off
        self._apply()
        Motor._instances.append(self)

    @classmethod
    def set_enabled(cls, enabled):
        """Start or stop all motors. Stopping remembers each motor's last command,
        so enabling again resumes exactly what the robot was doing."""
        cls._enabled = enabled
        for motor in cls._instances:
            motor._apply()

    def _set(self, direction, speed):
        self._direction = direction
        self._duty = int(65535 * speed / 100)  # speed range 0-100
        self._apply()

    def _apply(self):
        if Motor._enabled:
            self.mDir.value(self._direction)
            self.pwm.duty_u16(self._duty)
        else:
            self.pwm.duty_u16(0)

    def off(self):
        self._duty = 0
        self._apply()

    def Forward(self, speed=100):
        self._set(0, speed)

    def Reverse(self, speed=30):
        self._set(1, speed)

    def drive(self, speed):
        """Drive at a speed from -100 to 100; positive moves the robot forward."""
        speed = max(-100, min(100, speed))
        if speed >= 0:
            self.Reverse(speed)
        else:
            self.Forward(-speed)
