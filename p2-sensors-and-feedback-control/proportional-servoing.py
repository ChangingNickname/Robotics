import time
import brickpi3
from collections import deque
from sensor_orientation import initialize_sensor_orientation, turn_sensor

# Initialize BrickPi3
BP = brickpi3.BrickPi3()

# Configure the ultrasonic sensor on PORT_1
BP.set_sensor_type(BP.PORT_1, BP.SENSOR_TYPE.NXT_ULTRASONIC)

# Parameters for proportional control
DESIRED_DISTANCE = 30  # Target distance in cm
KP = 5                 # Proportional gain (tune this value)
POWER_LIMIT = 50       # Limit for motor power
READING_BUFFER = 5     # Number of readings for median filter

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
        return DESIRED_DISTANCE  # Default to the target distance if there's a sensor error

def proportional_control():
    """Adjusts motor speeds based on the distance error."""
    distance = get_filtered_distance()
    error = distance - DESIRED_DISTANCE
    speed = -KP * error  # Proportional control: negative to reduce error

    # Limit the speed to avoid exceeding motor capabilities
    speed = max(min(speed, POWER_LIMIT), -POWER_LIMIT)

    # Apply the same speed to both motors for forward/backward motion
    BP.set_motor_power(LEFT_MOTOR, speed)
    BP.set_motor_power(RIGHT_MOTOR, speed)

    # Debugging information
    print(f"Distance: {distance} cm, Error: {error}, Speed: {speed}")

try:
    initialize_sensor_orientation()  # Ensure sensor is facing forward
    # Main control loop
    while True:
        proportional_control()
        time.sleep(0.02)  # Small delay to reduce CPU usage


except KeyboardInterrupt:
    print("\nProgram interrupted! Stopping the robot.")
    BP.reset_all()  # Ensure the robot stops and resets

finally:
    print("Exiting... Resetting robot state.")
    BP.reset_all()
