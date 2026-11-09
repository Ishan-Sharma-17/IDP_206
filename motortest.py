from machine import Pin, PWM
from utime import sleep




def test_motor():
    motorleft = Motor(dirPin=0, PWMPin=1)  # Motor 3 is controlled from Motor Driv2 #1, which is on GP4/5
    motorright = Motor(dirPin=3, PWMPin=2)

    while True:
        print("Forward")
        motorleft.Forward()
        motorright.Forward()
        sleep(3)
        break




if __name__ == "__main__":
    test_motor()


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
