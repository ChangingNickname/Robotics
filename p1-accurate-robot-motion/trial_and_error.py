#!/usr/bin/env python

# Estimated values for the robot
# wheel_radius = 3.0    # cm
# wheelbase = 15.3      # cm

import time
import brickpi3

BP = brickpi3.BrickPi3()

# Function to move forward by a specified number of degrees
def move_forward(degrees, power_limit=50):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + degrees)
    time.sleep(2)

# Function to turn left by a specified number of degrees
def turn_left(degrees, power_limit=50):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)  # Left wheel backward
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - degrees)  # Right wheel forward
    time.sleep(2)

try:
    # Function to drive the robot in a square trajectory
    def square_trajectory():
        for _ in range(4):
            # move_forward(764, power_limit=50)  # Adjusted for 40 cm
            # move_forward(800, power_limit=50)
            # move_forward(820, power_limit=30)
            # move_forward(1000, power_limit=30)
            # move_forward(2000, power_limit=30)
            # move_forward(3000, power_limit=40)

            # change the caster wheel position
            # move_forward(2000, power_limit=30)
            # move_forward(1000, power_limit=30)
            # move_forward(810, power_limit=30)
            # move_forward(815, power_limit=30)
            move_forward(835, power_limit=30)
            time.sleep(2)

            # turn_left(245, power_limit=30)    # Adjusted for 90° (trial and error)
            # turn_left(245,power_limit=40)  # keep the power limit 40 same as move_forward
            # turn_left(200,power_limit=40) 
            # turn_left(220,power_limit=40) 
            turn_left(250,power_limit=40) 
    square_trajectory()

except KeyboardInterrupt:
    BP.reset_all()
