#!/usr/bin/env python

# Estimated values for the robot
# wheel_radius = 3.0    # cm
# wheelbase = 15.3      # cm

import time
import brickpi3

BP = brickpi3.BrickPi3()

def move_forward(degrees):
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + degrees)
    time.sleep(2)

def turn_left(degrees):
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) - degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + degrees)
    time.sleep(2)

try:
    def square_trajectory():
        for _ in range(4):
            move_forward(764)  # Adjusted for 40 cm
            turn_left(734)     # Adjusted for 90°

    square_trajectory()

except KeyboardInterrupt:
    BP.reset_all()
