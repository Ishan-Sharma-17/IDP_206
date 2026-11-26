from machine import Pin

led = Pin(12, Pin.OUT)

def main():
    while True:
        led.high()
    

if __name__ == "__main__":
    main()