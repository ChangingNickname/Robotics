import time
import brickpi3

BP = brickpi3.BrickPi3()

# Set up the touch sensors
BP.set_sensor_type(BP.PORT_3, BP.SENSOR_TYPE.TOUCH)  # Left touch sensor
BP.set_sensor_type(BP.PORT_2, BP.SENSOR_TYPE.TOUCH)  # Right touch sensor

# Movement parameters
DEFAULT_POWER = 30  # Base power limit
TURN_POWER = 40
TURN_ANGLE = 80
BACKWARD_DEGREES = 200

# Movement functions
def move_forward():
    """Moves the robot forward with power control."""
    print("moving forwards")
    BP.set_motor_limits(BP.PORT_B, DEFAULT_POWER)
    BP.set_motor_limits(BP.PORT_C, DEFAULT_POWER - 1.46)  # Adjusted for straight motion
    BP.set_motor_power(BP.PORT_B, DEFAULT_POWER)
    BP.set_motor_power(BP.PORT_C, DEFAULT_POWER)

def move_backward():
    """Moves the robot backward slightly."""
    print("Moving backwards")
    BP.set_motor_limits(BP.PORT_B, DEFAULT_POWER)
    BP.set_motor_limits(BP.PORT_C, DEFAULT_POWER - 1.46)
    BP.set_motor_power(BP.PORT_B, -30)
    BP.set_motor_power(BP.PORT_C, -30)
    # BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) - BACKWARD_DEGREES)
    # BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - BACKWARD_DEGREES)
    time.sleep(1)  # Allow time for movement
    BP.set_motor_power(BP.PORT_B, 0)
    BP.set_motor_power(BP.PORT_C, 0)

def turn_left():
    """Turns left by rotating wheels in opposite directions."""
    print("Turning left")
    BP.set_motor_limits(BP.PORT_B, TURN_POWER)
    BP.set_motor_limits(BP.PORT_C, TURN_POWER)
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + TURN_ANGLE)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - TURN_ANGLE)
    time.sleep(1)  # Allow time for turning

def turn_right():
    """Turns right by rotating wheels in opposite directions."""
    print("Turning right")
    BP.set_motor_limits(BP.PORT_B, TURN_POWER)
    BP.set_motor_limits(BP.PORT_C, TURN_POWER)
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) - TURN_ANGLE)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + TURN_ANGLE)
    time.sleep(1)  # Allow time for turning

def stop_robot():
    """Stops the robot immediately."""
    BP.set_motor_power(BP.PORT_B, 0)
    BP.set_motor_power(BP.PORT_C, 0)

# Sensor detection functions
def left_bump_detected():
    try:
        return BP.get_sensor(BP.PORT_3) == 1
    except brickpi3.SensorError:
        return False  # Ignore sensor errors

def right_bump_detected():
    try:
        return BP.get_sensor(BP.PORT_2) == 1
    except brickpi3.SensorError:
        return False  # Ignore sensor errors

# Main loop
try:
    while True:
        move_forward()  # Keep moving forward

        while True:
            left_b = left_bump_detected()
            right_b = right_bump_detected()

            if left_b or right_b:
                print("Collision detected, left: " + str(left_b) + " right: " + str(right_b))
                stop_robot()  # Stop before maneuvering

                # Move backward slightly
                move_backward()

                time.sleep(1)

                # Turn based on which sensor was triggered
                if right_b:
                    turn_left()
                elif left_b:
                    turn_right()
                
                break  # Resume moving forward

            time.sleep(0.5)  # Check for collisions every 100ms

except KeyboardInterrupt:
    print("\nProgram interrupted! Stopping the robot.")
    stop_robot()  # Ensure the robot stops
    BP.reset_all()  # Reset motors and sensors

finally:
    print("Exiting... Resetting robot state.")
    stop_robot()  # Stop movement on exit
    BP.reset_all()
