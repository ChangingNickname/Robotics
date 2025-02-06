'''This script models robot movement uncertainty using
a particle filter and displays particles on the web interface.'''

import time
import brickpi3
import random
import math


'''PARTICLE MOTION AND DISPLAY'''

'''CONCATENATE RESULTING PARTICLES'''
concat = False

NUM_PARTICLES = 100  # Number of particles
sigma_e, sigma_f, sigma_g = 0.5, 0.02, 0.05  # Noise standard deviations
index = 0

# Initialize all particles at (0, 0, 0)
particles = [(0, 0, 0) for _ in range(NUM_PARTICLES)]

def move_particles_forward(particles, D, sigma_e, sigma_f):
    """Move particles forward with added Gaussian noise."""
    new_particles = []
    global index
    for (x, y, theta) in particles[index*100:]:
        #e = random.gauss(0, 0.01)
        #f = random.gauss(0, 0.01)
        e = random.gauss(0, 0.5)
        f = random.gauss(0, 0.02)
        new_x = x + (D + e) * math.cos(theta)
        new_y = y + (D + e) * math.sin(theta)
        new_theta = theta + f
        new_particles.append((new_x, new_y, new_theta))
    if (concat):
        index += 1    
    return new_particles

def rotate_particles(particles, alpha, sigma_g):
    """Rotate particles with added Gaussian noise."""
    new_particles = []
    global index
    for (x, y, theta) in particles[index*100:]:
        g = random.gauss(0, sigma_g)
        new_theta = theta + alpha + g
        new_particles.append((x, y, new_theta))
    if (concat):
        index += 1
    return new_particles

def display_particles(particles):
    """Display particles using web interface."""
    translated_particles = []
    for (x, y, theta) in particles:
        translated_particles.append(((x+8)*10, 480-(y)*10 , theta))
    print("drawParticles:" + str(translated_particles))
    

    # Draw orientation lines
    #for (x, y, theta) in particles:
    #    x_end = x + 0.02 * math.cos(theta)  # Small line in direction of theta
    #    y_end = y + 0.02 * math.sin(theta)
    #    print("drawLine:" + str((x, y, x_end, y_end)))

def display_route():
    line1 = (80, 80, 480, 80)
    line2 = (480, 80, 480, 480)
    line3 = (480, 480, 80, 480)
    line4 = (80, 480, 80, 80)
    print ("drawLine:" + str(line1))
    print ("drawLine:" + str(line2))
    print ("drawLine:" + str(line3))
    print ("drawLine:" + str(line4))    

    
'''ROBOT MOVEMENT'''    
    
# Estimated values for the robot
# wheel_radius = 3.0    # cm
# wheelbase = 15.3      # cm


BP = brickpi3.BrickPi3()

# Movement parameters
DEFAULT_POWER = 50  # Base power limit
TURN_ANGLE = 250
DISTANCE = 835
DESIRED_DISTANCE = DISTANCE / 4

# Function to move forward by a specified number of degrees
def move_forward(degrees, power_limit=DEFAULT_POWER):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + degrees)
    time.sleep(2)
    global particles, index
    # Particle Motion
    if not (concat):
        particles = move_particles_forward(particles, 10, sigma_e, sigma_f)
    else:
        particles += move_particles_forward(particles, 10, sigma_e, sigma_f)
    


# Function to turn left by a specified number of degrees
def turn_left(degrees, power_limit=DEFAULT_POWER):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)  # Left wheel backward
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - degrees)  # Right wheel forward
    time.sleep(2)
    global particles, index
    # Particle Motion
    if not (concat):
        particles = rotate_particles(particles, math.pi / 2, sigma_g)
    else:
        particles += rotate_particles(particles, math.pi / 2, sigma_g)
    
    

try:
    # Function to drive the robot in a square trajectory
    def square_trajectory():
        # Execute the square trajectory (10cm steps, left turns)
        for _ in range(4):
            for _ in range(4):
                move_forward(DESIRED_DISTANCE, power_limit=30)
                display_particles(particles)
                time.sleep(2)
            turn_left(TURN_ANGLE,power_limit=40)
        display_route()
    display_route()
    square_trajectory()
    

except KeyboardInterrupt:
    BP.reset_all()
