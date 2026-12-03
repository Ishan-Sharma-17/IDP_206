from machine import Pin, I2C
from Classes.tof import VL53L0X
from utime import sleep

def main():
    i2c_bus = I2C(id=1, sda=Pin(18), scl=Pin(19))
    tof_sensor = VL53L0X(i2c_bus)
    tof_sensor.set_Vcsel_pulse_period(tof_sensor.vcsel_period_type[0], 18)
    tof_sensor.set_Vcsel_pulse_period(tof_sensor.vcsel_period_type[1], 14)

    tof_sensor.start()

    while True:
        print(f"Distance = {tof_sensor.read() / 10} cm")  # Check calibration!
        sleep(0.1)

if __name__ == "__main__":
    main()