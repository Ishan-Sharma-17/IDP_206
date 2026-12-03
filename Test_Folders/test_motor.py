from machine import Pin, PWM
from utime import sleep
from Classes.motor import Motor

def test_motor():
    motorleft = Motor(dirPin=4, PWMPin=5)
    motorright = Motor(dirPin=7, PWMPin=6)  

    while True:
        print("Forward")
        motorleft.Forward(80)
        motorright.Forward(78)
        sleep(3)
        break

if __name__ == "__main__":
    test_motor()