import time
from adafruit_pca9685 import PCA9685
from board import SCL, SDA
import busio

class ServoDriver:
    def __init__(self, bus_num=1, i2c_addresses=[0x40, 0x41], frequency=50):
        self.i2c = busio.I2C(SCL, SDA)
        self.frequency = frequency
        self.drivers = [PCA9685(self.i2c, address=addr) for addr in i2c_addresses]
        for driver in self.drivers:
            driver.frequency = self.frequency

    def set_servo_angle(self, servo_index: int, angle: float):
        # Map angle to pulse width: MG995 expects 1000-2000us pulses roughly for 0-180 degrees
        # PCA9685 12-bit: 4096 steps per 20ms period (50Hz)
        # pulse length per step = 20000us / 4096 ~ 4.88us
        min_pulse = 1000  # us
        max_pulse = 2000  # us

        if angle < 0.0: angle = 0.0
        if angle > 180.0: angle = 180.0

        pulse_length_us = min_pulse + (max_pulse - min_pulse) * (angle / 180.0)
        pulse_length_steps = int(pulse_length_us / 20000 * 4096)

        driver_index = servo_index // 16  # 0 or 1
        channel = servo_index % 16

        self.drivers[driver_index].channels[channel].duty_cycle = pulse_length_steps * 16

    def deactivate_all(self):
        for driver in self.drivers:
            for channel in range(16):
                driver.channels[channel].duty_cycle = 0

    def cleanup(self):
        for driver in self.drivers:
            driver.deinit()
