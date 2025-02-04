'''This script models robot movement uncertainty using
a particle filter and displays particles on the web interface.'''

import random
import math

NUM_PARTICLES = 100  # Number of particles
sigma_e, sigma_f, sigma_g = 0.01, 0.01, 0.01  # Noise standard deviations

# Initialize all particles at (0, 0, 0)
particles = [(0, 0, 0) for _ in range(NUM_PARTICLES)]

def move_particles_forward(particles, D, sigma_e, sigma_f):
    """Move particles forward with added Gaussian noise."""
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
    """Rotate particles with added Gaussian noise."""
    new_particles = []
    for (x, y, theta) in particles:
        g = random.gauss(0, sigma_g)
        new_theta = theta + alpha + g
        new_particles.append((x, y, new_theta))
    return new_particles

def display_particles(particles):
    """Display particles using web interface."""
    print("drawParticles:" + str(particles))

    # Draw orientation lines
    for (x, y, theta) in particles:
        x_end = x + 0.02 * math.cos(theta)  # Small line in direction of theta
        y_end = y + 0.02 * math.sin(theta)
        print("drawLine:" + str((x, y, x_end, y_end)))

# Execute the square trajectory (10cm steps, left turns)
for _ in range(4):
    particles = move_particles_forward(particles, 0.1, sigma_e, sigma_f)
    display_particles(particles)
    
    particles = rotate_particles(particles, math.pi / 2, sigma_g)
    display_particles(particles)
