from servo import Servo
from machine import Pin

def main():
    #heading, dest = get_somewhere("S0", "B5L", heading_initial=0)
    servo1 = Servo(Pin(15))
    servo2 = Servo(Pin(13))
    servo1.set_angle(10)
    servo2.set_angle(10)

if __name__ == "__main__":
    main()