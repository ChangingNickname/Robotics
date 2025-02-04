'''This script reads the sonar sensor values and helps in calibrating its accuracy.'''
import nxt.locator
from nxt.sensor import Ultrasonic
import time

# Connect to the NXT Brick
brick = nxt.locator.find_one_brick()
sonar = Ultrasonic(brick, nxt.PORT_4)

def read_sonar():
    """Read the sonar sensor value."""
    return sonar.get_sample()

# Continuous reading for calibration
while True:
    distance = read_sonar()
    print("Sonar reading:", distance, "cm")
    time.sleep(1)
