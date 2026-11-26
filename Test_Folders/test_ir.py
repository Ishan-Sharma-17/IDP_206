from machine import Pin, PWM, ADC
from utime import sleep_ms

ir_sensor = ADC(Pin(26))

def main():
    while True:
        print(ir_sensor.read_u16())
        sleep_ms(100)

if __name__ == "__main__":
    main()
    

