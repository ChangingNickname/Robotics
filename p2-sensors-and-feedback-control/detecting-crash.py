import time
import brickpi3

BP = brickpi3.BrickPi3()
BP.set_sensor_type(BP.PORT_1, BP.SENSOR_TYPE.TOUCH) # CHANGE THIS VALUE
BP.set_sensor_type(BP.PORT_2, BP.SENSOR_TYPE.TOUCH) # CHANGE THIS VALUE

# Function to move forward by a specified number of degrees
def move_forward(power_limit=50):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_dps(BP.PORT_B, 10)
    BP.set_motor_dps(BP.PORT_C, 10)

def move_backward(degrees, power_limit=50):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) - degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - degrees)
    time.sleep(2)  

def left_bump_detected():
    return BP.get_sensor(BP.PORT_1) == 1 # CHANGE THIS VALUE

def right_bump_detected():
    return BP.get_sensor(BP.PORT_2) == 1 # CHANGE THIS VALUE

# Function to turn left by a specified number of degrees
def turn(degrees, power_limit=50):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)  # Left wheel backward
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - degrees)  # Right wheel forward
    time.sleep(2)



try:
    while True:
        move_forward(power_limit=30)
        while True:
            left_b = left_bump_detected()
            right_b = right_bump_detected()
            if left_b or right_b:
                BP.reset_all()
                move_backward(200, power_limit=30)
                if(right_b):
                    turn(80,power_limit=40) 
                else:
                    turn(-80,power_limit=40)
                break
            time.sleep(0.1)        
except KeyboardInterrupt:
    BP.reset_all()
