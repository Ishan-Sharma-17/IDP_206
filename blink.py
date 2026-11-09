from machine import Pin
from utime import sleep

pin = Pin(10, Pin.IN)

print("LED starts flashing...")
while True:
    try:
        print(pin.value())
        sleep(1) # sleep 1sec
    except KeyboardInterrupt:
        break
pin.off()
print("Finished.")
