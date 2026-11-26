from machine import Pin, PWM, ADC
from utime import sleep_ms

hall_sensor = ADC(Pin(28))

def main():
    while True:
        print(hall_sensor.read_u16() - 38500)
        sleep_ms(100)

if __name__ == "__main__":
    main()
    

