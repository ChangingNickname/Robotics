'''This script allows the robot to navigate towards 
user-specified waypoints using odometry-based motion.'''
import random
import math

NUM_PARTICLES = 100
sigma_e, sigma_f, sigma_g = 0.01, 0.01, 0.01

# Initialize particles at (0,0,0)
particles = [(0, 0, 0) for _ in range(NUM_PARTICLES)]

def move_particles_forward(particles, D, sigma_e, sigma_f):
    """Move particles forward with noise."""
    new_particles = []
    for (x, y, theta) in particles:
        e = random.gauss(0, sigma_e)
        f = random.gauss(0, sigma_f)
        new_x = x + (D + e) * math.cos(theta)
        new_y = y + (D + e) * math.sin(theta)
        new_theta = theta + f
        new_particles.append((new_x, new_y, new_theta))
    return new_particles

def rotate_particles(particles, alpha, sigma_g):
    """Rotate particles with noise."""
    new_particles = []
    for (x, y, theta) in particles:
        g = random.gauss(0, sigma_g)
        new_theta = theta + alpha + g
        new_particles.append((x, y, new_theta))
    return new_particles

def estimate_position(particles):
    """Estimate robot's position as the mean of particles."""
    x_mean = sum(x for x, y, theta in particles) / len(particles)
    y_mean = sum(y for x, y, theta in particles) / len(particles)
    theta_mean = sum(theta for x, y, theta in particles) / len(particles)
    return x_mean, y_mean, theta_mean

def navigate_to_waypoint(particles, Wx, Wy):
    """Navigate the robot to the specified waypoint."""
    x, y, theta = estimate_position(particles)
    
    theta_goal = math.atan2(Wy - y, Wx - x)
    turn_angle = theta_goal - theta

    # Rotate first
    particles = rotate_particles(particles, turn_angle, sigma_g)
    print("drawParticles:" + str(particles))  # Display updated particles
    
    # Draw movement path
    print("drawLine:" + str((x, y, Wx, Wy)))

    # Move forward
    distance = math.sqrt((Wx - x)**2 + (Wy - y)**2)
    particles = move_particles_forward(particles, distance, sigma_e, sigma_f)
    print("drawParticles:" + str(particles))  # Display updated particles

# Interactive input for navigation
while True:
    Wx = float(input("Enter target X (meters): "))
    Wy = float(input("Enter target Y (meters): "))
    navigate_to_waypoint(particles, Wx, Wy)
