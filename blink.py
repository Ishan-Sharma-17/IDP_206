from machine import Pin
from utime import sleep

line_left = Pin(11, Pin.IN) #Left-most line sensor
line_leftMid = Pin(10, Pin.IN) #Left middle line sensor
line_right= Pin(9, Pin.IN) #Right-most line sensor 
line_rightMid = Pin(8, Pin.IN) #Right middle  line sensor

print("LED starts flashing...")
while True:
    try:
        print(line_left.value(), line_leftMid.value(), line_rightMid.value(), line_right.value())
        sleep(0.1) # sleep 1sec
    except KeyboardInterrupt:
        break

print("Finished.")
