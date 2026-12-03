from Classes.servo import Servo
from machine import Pin

def main():
    #heading, dest = get_somewhere("S0", "B5L", heading_initial=0)
    # servo 2 is vertical, servo 1 is horizontal
    servo1 = Servo(Pin(15))
    servo2 = Servo(Pin(13))
    servo1.set_angle(20)
    servo2.set_angle(0)

if __name__ == "__main__":
    main()