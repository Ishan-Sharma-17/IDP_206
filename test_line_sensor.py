from machine import Pin
from utime import sleep_ms

line_left = Pin(11, Pin.IN) #Left-most line sensor
line_leftMid = Pin(10, Pin.IN) #Left middle line sensor
line_right= Pin(9, Pin.IN) #Right-most line sensor
line_rightMid = Pin(8, Pin.IN) #Right middle line sensor

def main():
    while True:
        print(line_left.value(), line_leftMid.value(), line_rightMid.value(), line_right.value())
        sleep_ms(100)

if __name__ == "__main__":
    main()
