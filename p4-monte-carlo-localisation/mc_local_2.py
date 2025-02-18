'''This script allows the robot to navigate towards 
user-specified waypoints using odometry-based motion.'''
import time
import brickpi3
import random
import math
import statistics
import numpy as np

# sigma_e, sigma_f, sigma_g = 0.5, 0.02, 0.05  # Noise standard deviations (for 10cm forward, pi/2 radians turned)
var_per_d_e, var_per_d_f, var_per_a_g = 0.025, 0.025, 0.00159     # Variance relative to distance moved / angle turned
sigma_s = 0.01 # standard deviation of sensor readings
const_k = 0.000001 # constant used for giving 'heavy tails'/robustness to likelihood

# Initialize particles at (0,0,0,1/NUM_PARTICLES)
NUM_PARTICLES = 100
particles = [(0.84, 0.3, 0, 1/NUM_PARTICLES) for _ in range(NUM_PARTICLES)]

BP = brickpi3.BrickPi3()

# Movement parameters
DEFAULT_POWER = 50  # Base power limit
TURN_ANGLE = 250 # 250 = pi/2 radians clockwise  ==>  deg/rad = 500/pi
DEG_PER_RAD = 520/ math.pi
DISTANCE = 835 # 835 = 0.4 m ==> deg/m = 835/0.4 = 2087.5
DEG_PER_METRE = 2080
DESIRED_DISTANCE = DISTANCE / 4

# Parameters for scale conversion to display
SCALE = 200
OFFSET = 250

# Function to move forward by a specified number of degrees
def move_forward(degrees, power_limit=DEFAULT_POWER):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + degrees)
    time.sleep(4)

# Function to turn left by a specified number of degrees
def turn_left(degrees, power_limit=DEFAULT_POWER):
    BP.set_motor_limits(BP.PORT_B, power_limit)  # Limit power for left wheel
    BP.set_motor_limits(BP.PORT_C, power_limit-1.46)  # Limit power for right wheel
    BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + degrees)  # Left wheel backward
    BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) - degrees)  # Right wheel forward
    time.sleep(2)

def move_particles_forward(particles, D):
    """Move particles forward with noise."""
    new_particles = []
    for (x, y, theta, w) in particles:
        e = random.gauss(0, math.sqrt(D * var_per_d_e))
        f = random.gauss(0, math.sqrt(D * var_per_d_f))
        new_x = x + (D + e) * math.cos(theta)
        new_y = y + (D + e) * math.sin(theta)
        new_theta = theta + f
        new_particles.append((new_x, new_y, new_theta, w))
    return new_particles

def rotate_particles(particles, alpha):
    """Rotate particles with noise."""
    new_particles = []
    for (x, y, theta, w) in particles:
        g = random.gauss(0, math.sqrt(abs(alpha * var_per_a_g)))
        new_theta = theta + alpha + g
        new_particles.append((x, y, new_theta, w))
    return new_particles

def estimate_position(particles):
    """Estimate robot's position as the mean of particles."""
    x_mean = sum(x for x, _, _, _ in particles) / len(particles)
    y_mean = sum(y for _, y, _, _ in particles) / len(particles)
    theta_mean = sum(theta for _, _, theta, _ in particles) / len(particles)
    #print("estimate point" + str(x_mean))
    #print(y_mean)
    #print(theta_mean)
    return x_mean, y_mean, theta_mean

def translate_point(point):
    (x, y, theta, w) = point
    return (x * SCALE + OFFSET,  -SCALE * y + SCALE + OFFSET, theta, w)

def translate_particles(particles):
    t_particles = []
    for point in particles:
        t_particles.append(translate_point(point))
    return t_particles

# Before resampling, weights must sum to 1:
def normalize_weights(particles):
    """ Normalize particle weights so they sum to 1 """
    total_weight = sum(w for (_, _, _, w) in particles)
    if total_weight == 0:
        return [(x, y, theta, 1 / len(particles)) for (x, y, theta, w) in particles]
    return [(x, y, theta, w / total_weight) for (x, y, theta, w) in particles]

# Once weights are normalized, resample particles based on likelihood:
def resample_particles(particles):
    """ Resample particles using Roulette Wheel Selection """
    cumulative_weights = []
    total_weight = sum(w for (_, _, _, w) in particles)
    
    cumulative_sum = 0
    for x, y, theta, w in particles:
        cumulative_sum += w / total_weight
        cumulative_weights.append((x, y, theta, cumulative_sum))
    
    new_particles = []
    for _ in range(len(particles)):
        r = random.uniform(0, 1)
        for x, y, theta, c_weight in cumulative_weights:
            if r <= c_weight:
                new_particles.append((x, y, theta, 1 / len(particles)))  # New weights are uniform
                break
    return new_particles

def get_sonar_reading():
    """Read sonar sensor value and apply systematic correction."""
    readings = []
    while(len(readings) < 10):
        time.sleep(0.05)
        try:
            raw_value = BP.get_sensor(BP.PORT_1)  # Read sensor value
            corrected_value = raw_value # Subtract 7 cm bias from calibration
            readings.append(max(0, corrected_value))  # Ensure non-negative value
        except brickpi3.SensorError:
            pass
    return statistics.mean(readings)

def navigate_to_waypoint(Wx, Wy):
    global particles
    """Navigate the robot to the specified waypoint."""
    # 1. Estimate robot's position
    x, y, theta = estimate_position(particles)
    
    # 2. Compute angle to goal
    theta_goal = math.atan2(Wy - y, Wx - x)
    turn_angle = theta_goal - theta
    if turn_angle > math.pi:
        turn_angle -= 2 * math.pi # Keep angle within [-pi, pi]
    elif turn_angle < - math.pi:
        turn_angle += 2 * math.pi
        
    # 3. Rotate
    # Rotate first
    print("theta goal " + str(theta_goal))
    print(turn_angle)
    turn_left(turn_angle * DEG_PER_RAD)
    particles = rotate_particles(particles, turn_angle)
    t_particles = translate_particles(particles)
    print("drawParticles:" + str(t_particles))  # Display updated particles
    
    time.sleep(1)
    
    # Draw movement path
    (tx,ty, _, _) = translate_point((x, y, theta, 0))
    (tWx, tWy, _, _) = translate_point((Wx, Wy, 0, 0))
    print("drawLine:" + str((tx, ty, tWx, tWy)))

    # 4. Move forward
    distance = math.sqrt((Wx - x)**2 + (Wy - y)**2)
    move_forward(distance * DEG_PER_METRE)
    particles = move_particles_forward(particles, distance)
    print("drawParticles:" + str(translate_particles(particles)))

    localise()
    
def localise():
    global particles
    
    BP.set_motor_limits(BP.PORT_B, 25)
    BP.set_motor_position(BP.PORT_D, 0)
    
    for de in range(0, 360, 45):
        BP.set_motor_position(BP.PORT_D, de + 2)
    # 5. Read sonar measurement
        sonar_reading = get_sonar_reading()
        print(sonar_reading)
        if sonar_reading < 150: 
            # 6. Update particle weights
            particles = [(x, y, theta, w * calculate_likelihood(x, y, theta + de * (math.pi / 180), sonar_reading)) for (x, y, theta, w) in particles]
            particles = normalize_weights(particles)  
        time.sleep(0.5)

    # 8. Resample particles
    particles = resample_particles(particles)

    # 9. Display updated particles
    print("drawParticles:" + str(translate_particles(particles)))
    
    
def calculate_likelihood(x, y, theta, z):
    distances = []
    for w in walls:
        ax, ay, bx, by = w[0][0], w[0][1], w[1][0], w[1][1]
        if((by - ay) * math.cos(theta) - (bx - ax) * math.sin(theta) == 0):
            d = 9999
        else:
            d = ((by - ay) * (ax - x) - (bx - ax) * (ay - y)) / ((by - ay) * math.cos(theta) - (bx - ax) * math.sin(theta))
        if d < 0: d = 9999
        distances.append(d)
    ids = np.argsort(distances)
    for id in ids:
        m = distances[id]
        xc = x + m * math.cos(theta)
        yc = y + m * math.sin(theta)
        w = walls[id]
        ax, ay, bx, by = w[0][0], w[0][1], w[1][0], w[1][1]
        if ((xc>=ax and xc<=bx) or (xc<=ax and xc>=bx)) and ((yc>=ay and yc<=by) or (yc<=ay and yc>=by)):
            likelihood = math.exp(-(z - m) ** 2 / (2 * sigma_s ** 2)) + const_k
            print(likelihood)
            return likelihood
    return const_k
    

BP.set_sensor_type(BP.PORT_1, BP.SENSOR_TYPE.NXT_ULTRASONIC)

walls = [[(0,0),(1,0)],[(1,0),(1,1)],[(1,1),(0,1)],[(0,0),(0,1)]]
#walls = [[(0,0),(0,1.68)],
         #[(0,1.68),(0.84,1.68)],
         #[(0.84,1.26),(0.84,2.1)], 
         #[(0.84,2.1),(1.68,2.1)],
         #[(1.68,2.1),(1.68,0.84)],
         #[(1.68,0.84),(2.1,0.84)],
         #[(2.1,0.84),(2.1,0)],
         #[(2.1,0),(0,0)]]
# O 0 0
# A 0 168
# B 84 168
# C 84 126
# D 84 210
# E 168 210
# F 168 84
# G 210 84
# H 210 0

# Interactive input for navigation
wpx = [0.25,]
wpy = [0.25,]
#wpx = [0.84, 1.04, 1.24, 1.44, 1.64, 1.8, 1.8, 1.6, 1.38, 1.38, 1.38, 1.38, 1.38, 1.38, 1.38, 1.14, 1.14, 1.14, 1.14, 1.14, 0.94, 0.84, 0.84, 0.84, 0.84]
#wpy = [0.3, 0.3, 0.3, 0.3, 0.3, 0.3, 0.54, 0.54, 0.54, 0.74, 0.94, 1.14, 1.34, 1.54, 1.68, 1.68, 1.48, 1.28, 1.08, 0.84, 0.84, 0.84, 0.64, 0.44, 0.3]
#1. (84, 30)
#2. (180, 30)
#3. (180, 54)
#4. (138, 54)
#5. (138, 168)
#6. (114, 168)
#7. (114, 84)
#8. (84, 84)
#9. (84, 30)

calculate_likelihood(0, 0, 0, 0.5)

MANUAL_INPUT = False

try:
    if (not(MANUAL_INPUT)):
        for i in range(1, len(wpx)):
            navigate_to_waypoint(wpx[i], wpy[i])
    else:
        while True:
            Wx = float(input("Enter target X (meters): "))
            Wy = float(input("Enter target Y (meters): "))
            navigate_to_waypoint(Wx, Wy)
        
except KeyboardInterrupt:
    BP.reset_all()