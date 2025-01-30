import time
import brickpi3
from collections import deque
from sensor_orientation import initialize_sensor_orientation, turn_sensor

# Initialize BrickPi3
BP = brickpi3.BrickPi3()

# Configure the ultrasonic sensor on PORT_1 (adjust if needed)
BP.set_sensor_type(BP.PORT_1, BP.SENSOR_TYPE.NXT_ULTRASONIC)

# Parameters for proportional control
DESIRED_DISTANCE = 30  # Target distance from the wall (in cm)
KP = 5                 # Proportional gain (adjust this for better performance)
BASE_SPEED = 50        # Constant base speed
READING_BUFFER = 5     # Number of readings for median filtering

# Motor ports
LEFT_MOTOR = BP.PORT_B
RIGHT_MOTOR = BP.PORT_C

# Maintain a buffer of recent sensor readings for filtering
distance_buffer = deque(maxlen=READING_BUFFER)

def get_filtered_distance():
    """Reads the distance from the ultrasonic sensor and applies median filtering."""
    try:
        distance = BP.get_sensor(BP.PORT_1)
        distance_buffer.append(distance)
        # Return the median of the buffer
        return sorted(distance_buffer)[len(distance_buffer) // 2]
    except brickpi3.SensorError:
        return DESIRED_DISTANCE  # Default to target distance if there's a sensor error

def wall_following_control():
    """Controls the robot to maintain a fixed distance from the wall."""
    distance = get_filtered_distance()
    error = distance - DESIRED_DISTANCE

    # Calculate wheel speeds based on the proportional control formula
    right_speed = BASE_SPEED + (KP * error) / 2
    left_speed = BASE_SPEED - (KP * error) / 2

    # Limit wheel speeds to a safe range (-100 to 100)
    right_speed = max(min(right_speed, 100), -100)
    left_speed = max(min(left_speed, 100), -100)

    # Set motor speeds
    BP.set_motor_power(RIGHT_MOTOR, right_speed)
    BP.set_motor_power(LEFT_MOTOR, left_speed)

    # Debugging information
    print(f"Distance: {distance} cm, Error: {error}, Left Speed: {left_speed}, Right Speed: {right_speed}")

try:
    initialize_sensor_orientation()  # Start with the sensor forward
    turn_sensor(-90)  # Point sensor left for wall following
    # Main control loop
    while True:
        wall_following_control()
        time.sleep(0.02)  # Small delay to reduce CPU usage

except KeyboardInterrupt:
    print("\nProgram interrupted! Stopping the robot.")
    BP.reset_all()  # Ensure the robot stops and resets

finally:
    print("Exiting... Resetting robot state.")
    BP.reset_all()
