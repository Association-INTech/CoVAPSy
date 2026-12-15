import signal
import time

import numpy as np

from src.drivers.lidar import Lidar
from src.drivers.master_i2c import I2CArduino

IP = "192.168.0.10"
PORT = 10940
START = 0
END = 1080

running = True

def signal_handler(sig, frame):
    global running
    print("\nArrêt demandé (Ctrl+C).")
    running = False

class BenchRig:
    def __init__(self):
        self.target_speed = 0
        self.direction = 0

        self.initial_time = time.monotonic()
        self.last_cmd_time = time.monotonic()

        self.camera = None
        self.arduino_I2C = None

    def _load_drivers(self):
        print("Driver init")
        print("Arduino I2C init")
        self.arduio_I2C = I2CArduino(None)
        
        print("Lidar init...")
        self.lidar = Lidar(IP, PORT, start_step=START)
        self.lidar.stop()
        self.lidar.start_continuous(START, END)

    def set_command(self):
        self.arduio_I2C = I2CArduino(self)


def main():
    global running

    signal.signal(signal.SIGINT, signal_handler)

    print("stop lidar...")


if __name__ == "__main__":
    main()