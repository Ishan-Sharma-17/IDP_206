from machine import Pin, PWM
from utime import sleep

line_left = Pin(4, Pin.IN) #Left-most line sensor
line_leftMid = Pin(8, Pin.IN) #Left middle line sensor
line_right= Pin(10, Pin.IN) #Right-most line sensor 
line_rightMid = Pin(7, Pin.IN) #Right middle line sensor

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


def turn_90(motorleft, motorright, turn_left, speed=70):
    """Pivot until the middle sensors lose and then reacquire the line."""

    # Keep moving forward until both middle sensors lose the line
    while line_leftMid.value() == 1 or line_rightMid.value() == 1:
        motorleft.Forward(95)
        motorright.Forward(100)
        sleep(0.01)

    # Stop after the robot has passed the edge
    motorleft.off()
    motorright.off()
    sleep(0.5)

    # Pivot toward the turn
    if turn_left:
        motorleft.drive(-speed)
        motorright.drive(speed)
    else:
        motorleft.drive(speed)
        motorright.drive(-speed)

    # Keep pivoting until either middle sensor finds the new line
    while line_leftMid.value() == 0 and line_rightMid.value() == 0:
        sleep(0.01)

    # Stop the motors
    motorleft.off()
    motorright.off()


def test_line():
    motorleft = Motor(dirPin=0, PWMPin=1)
    motorright = Motor(dirPin=3, PWMPin=2)

    left_speed = 95
    right_speed = 100
    turn_speed_factor = 0.7

    sleep(1)

    while True:
        left = line_left.value()
        right = line_right.value()
        leftMid = line_leftMid.value()
        rightMid = line_rightMid.value()

        # An outer sensor plus both middle sensors indicates a 90-degree turn.
        if left == 1 and leftMid == 1 and rightMid == 1:
            turn_90(motorleft, motorright, turn_left=True)
            continue
        elif right == 1 and leftMid == 1 and rightMid == 1:
            turn_90(motorleft, motorright, turn_left=False)
            continue

        # Line correction using only the two middle sensors.
        if leftMid == 1 and rightMid == 1:
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed)
        elif leftMid == 1 and rightMid == 0:
            motorleft.Forward(left_speed * turn_speed_factor)
            motorright.Forward(right_speed)
        elif leftMid == 0 and rightMid == 1:
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed * turn_speed_factor)



if __name__ == "__main__":
    test_line()

# The robot moves forward while following the line until all three sensors
# (both middle sensors and one outer sensor) detect the line. This triggers
# turn_90(), which first lets the robot continue forward until both middle
# sensors lose contact with the line. The motors then stop for 0.5 seconds,
# after which the robot pivots left or right until a middle sensor detects the
# new line. The turn loop ends, and the main line-correction algorithm resumes.