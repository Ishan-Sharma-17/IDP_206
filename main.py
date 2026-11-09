from machine import Pin, PWM
from utime import sleep

line_left = Pin(8, Pin.IN)
line_right = Pin(7, Pin.IN)

class Motor:
    def __init__(self, dirPin, PWMPin):
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self.pwm.duty_u16(0)  # set duty cycle - 0=off
        
    def off(self):
        self.pwm.duty_u16(0)
        
    def Forward(self, speed=100):
        self.mDir.value(0)                     # forward = 0 reverse = 1 motor
        self.pwm.duty_u16(int(65535 * speed / 100))  # speed range 0-100 motor

    def Reverse(self, speed=30):
        self.mDir.value(1)
        self.pwm.duty_u16(int(65535 * speed / 100))

    def drive(self, speed):
        """Drive at a speed from -100 to 100; positive moves the robot forward."""
        speed = max(-100, min(100, speed))
        if speed >= 0:
            self.Reverse(speed)
        else:
            self.Forward(-speed)


def test_line():
    motorleft = Motor(dirPin=0, PWMPin=1)  # Motor 3 is controlled from Motor Driv2 #1, which is on GP4/5
    motorright = Motor(dirPin=3, PWMPin=2)
    left_speed = 95
    right_speed = 100
    correction = 0
    correction_step = 1
    max_correction = 40

    sleep(1)

    while True:

        left = line_left.value()         # Value of the left line sensor (1 if seeing line, 0 if not seeing line)
        right = line_right.value()       # Value of the right line sensor (1 if seeing line, 0 if not seeing line)
    
        if left == 1 and right == 0:
            # The line is on the left, so gradually steer left.
            correction = max(-max_correction, correction - correction_step)
        elif right == 1 and left == 0:
            # The line is on the right, so gradually steer right.
            correction = min(max_correction, correction + correction_step)
        else:
            # Drive straight when both sensors agree.
            correction = 0

        # A negative correction slows the left motor; a positive correction
        # slows the right motor.
        motorleft.drive(left_speed + correction)
        motorright.drive(right_speed - correction)

        print("right sensor:", right)
        print("left sensor:", left)

        sleep(0.01)

# MAIN FUNCTION
if __name__ == "__main__":
    test_line()

