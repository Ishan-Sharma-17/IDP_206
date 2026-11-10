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


def test_line():
    motorleft = Motor(dirPin=0, PWMPin=1)  # Motor 3 is controlled from Motor Driv2 #1, which is on GP4/5
    motorright = Motor(dirPin=3, PWMPin=2)

    left_speed = 95
    right_speed = 100

    turnLeft = False
    turnRight = False

    sleep(1)

    while True:
        left = line_left.value()
        right = line_right.value()
        leftMid = line_leftMid.value()
        rightMid = line_rightMid.value()

        # if turnLeft:
        #     while leftMid == 0:
        #         motorleft.drive(left_speed*0.7)
        #         leftMid = line_leftMid.value()
        #     turnLeft = False

        # if turnRight:
        #     while rightMid == 0:
        #         motorright.drive(right_speed*0.7)
        #         rightMid = line_rightMid.value()
        #     turnRight = False

        #Line Correction Logic
        if leftMid == 1 and rightMid == 1:
            # Both sensors see the line, drive straight
            motorleft.Forward(left_speed)
            motorright.Forward(right_speed)

        elif leftMid == 1 and rightMid == 0:
            while (leftMid == 1 and rightMid == 0):
                # The line is on the left, so gradually steer left.
                #correction = max(-max_correction, correction - correction_step)
                motorleft.Forward(left_speed*0.7)
                leftMid = line_leftMid.value()
                rightMid = line_rightMid.value()

        elif leftMid == 0 and rightMid == 1:
            while (leftMid == 0 and rightMid == 1):
                # The line is on the right, so gradually steer right.
                #correction = min(max_correction, correction + correction_step)
                motorright.Forward(right_speed*0.7)
                leftMid = line_leftMid.value()
                rightMid = line_rightMid.value()

        #Turning Logic
        # if left == 1 and leftMid == 1 and rightMid == 1:
        #     #Turn Left condition
        #     turnLeft = True
        #     while (left != 0 and leftMid != 0 and rightMid != 0):
        #         left = line_left.value()
        #         leftMid = line_leftMid.value()
        #         rightMid = line_rightMid.value()

        # elif right == 1 and leftMid == 1 and rightMid == 1:
        #     #Turn Right condition
        #     turnRight = True
        #     while (right != 0 and leftMid != 0 and rightMid != 0):
        #         right = line_right.value()
        #         leftMid = line_leftMid.value()
        #         rightMid = line_rightMid.value()
            





# MAIN FUNCTION
if __name__ == "__main__":
    test_line()

