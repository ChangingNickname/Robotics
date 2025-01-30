import time
import brickpi3

BP = brickpi3.BrickPi3()

# Motor port for sensor orientation
SENSOR_MOTOR = BP.PORT_D

# Preset angles for convenience
FORWARD_ANGLE = 0
LEFT_ANGLE = -90
RIGHT_ANGLE = 90

def initialize_sensor_orientation():
    """Set the sensor to its initial forward-facing position."""
    print("Initializing sensor orientation to forward (0°).")
    BP.set_motor_position(SENSOR_MOTOR, FORWARD_ANGLE)
    time.sleep(1)  # Allow time for movement

def turn_sensor(angle):
    """
    Turns the sensor to a specific angle.
    :param angle: Desired angle (in degrees, e.g., 0 for forward, -90 for left, 90 for right).
    """
    print(f"Turning sensor to {angle}°.")
    BP.set_motor_position(SENSOR_MOTOR, angle)
    time.sleep(1)  # Allow time for movement

def reset_sensor():
    """Resets the sensor motor."""
    print("Resetting sensor orientation.")
    BP.reset_all()
