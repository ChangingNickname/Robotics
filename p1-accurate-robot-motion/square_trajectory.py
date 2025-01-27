#!/usr/bin/env python

from __future__ import print_function  # use Python 3 syntax but make it compatible with Python 2
from __future__ import division        #                           ''

import time
import brickpi3  # import the BrickPi3 drivers

BP = brickpi3.BrickPi3()  # Create an instance of the BrickPi3 class. BP will be the BrickPi3 object.

# Robot parameters
wheel_radius = 3.0  # cm
wheelbase = 15.3    # cm

def move_forward(distance_cm, speed_dps):
    """
    Moves the robot forward a specified distance in cm at a given speed (degrees per second).
    """
    BP.set_motor_limits(BP.PORT_B, 50, speed_dps)  # Limit power to 50% and set speed
    BP.set_motor_limits(BP.PORT_C, 50, speed_dps)  # Limit power to 50% and set speed
    degrees = (distance_cm / (2 * 3.14 * wheel_radius)) * 360
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + degrees)
    time.sleep(2)  # Adjust timing if needed

def turn_left(angle_deg, speed_dps):
    """
    Rotates the robot left by a specified angle in degrees at a given speed (degrees per second).
    """
    BP.set_motor_limits(BP.PORT_B, 50, speed_dps)  # Limit power to 50% and set speed
    BP.set_motor_limits(BP.PORT_C, 50, speed_dps)  # Limit power to 50% and set speed
    wheel_rotation = (wheelbase * 3.14 * angle_deg / 360) / (2 * 3.14 * wheel_radius) * 360
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) - wheel_rotation)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + wheel_rotation)
    time.sleep(2)  # Adjust timing if needed

try:
    # Perform a 40 cm square trajectory
    for _ in range(4):  # Repeat 4 times to form a square
        move_forward(40, 180)  # Move forward 40 cm
        turn_left(90, 180)     # Turn left 90 degrees

except KeyboardInterrupt:
    BP.reset_all()  # Unconfigure the sensors, disable the motors, and restore the LED to the control of the BrickPi3 firmware.
