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


def test_line():
    motorleft = Motor(dirPin=0, PWMPin=1)  # Motor 3 is controlled from Motor Driv2 #1, which is on GP4/5
    motorright = Motor(dirPin=3, PWMPin=2)

    leftflag = False;
    rightflag = False;

    sleep(1)

    while True:
    
        if line_left.value() == 0 and line_right.value() == 0:
            motorleft.Reverse(95)
            motorright.Reverse(100)

        # if (line_left.value() == 1) and not leftflag:
        #     leftflag = True
        # elif (line_left.value() == 0) and leftflag:
        #     motorleft.Reverse(50)
        #     motorright.Reverse(100)
        # elif (line_left.value() == 1) and leftflag:
        #     leftflag = False

        # if (line_right.value() == 1) and not rightflag:
        #     rightflag = True
        # elif (line_right.value() == 0) and rightflag:
        #     motorright.Reverse(50)
        #     motorleft.Reverse(95)
        # elif (line_right.value() == 1) and rightflag:
        #     rightflag = False

        if (line_left.value()):
            motorleft.Reverse(60)
            motorright.Reverse(100)
            #print("Turning right")
        
        if (line_right.value()):
            motorright.Reverse(60)
            motorleft.Reverse(95)
            #print("Turning left")

        print("right sensor:", line_right.value())
        print("left sensor:",line_left.value())

        print("left flag", leftflag)
        print("right flag", rightflag)

        sleep(0.05)

        

        



if __name__ == "__main__":
    test_line()



