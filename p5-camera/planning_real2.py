import time
import math
import cv2
import numpy as np
from picamera2 import Picamera2
import brickpi3  # For motor control

# Initialize BrickPi3
BP = brickpi3.BrickPi3()

# Initialize Camera
picam2 = Picamera2()
picam2.start()

# Load the inverse homography matrix from calibration
H_inv = np.loadtxt("homography_inv.txt")  # Ensure this file exists

# Movement Constants
ROBOTRADIUS = 0.15  # Robot size (meters)
BARRIERRADIUS = 0.06  # Obstacle size (meters)
SAFEDIST = 0.2  # Minimum safe distance from obstacles
W = 2 * ROBOTRADIUS  # Wheel width (meters)
MAXVELOCITY = 0.5  # Max speed per wheel (m/s)
MAXACCELERATION = 0.5  # Max acceleration per wheel (m/s^2)
dt = 0.1  # Control loop time step
FORWARDWEIGHT = 15  # Encourage forward motion
OBSTACLEWEIGHT = 12  # Penalize risky movements
TURN_VELOCITY = 0.3  # Turning speed when stuck

# Motor power correction (ensures straight-line motion)
DEFAULT_POWER = 50  # Base power limit
POWER_CORRECTION = 1.46  # Right wheel needs less power to move straight

# Initial robot state
x, y, theta = 0.0, 0.0, 0.0  # Robot starts at (0,0) facing forward
vL, vR = 0.0, 0.0  # Initial wheel velocities

# Obstacle storage
barriers = []  # List of detected obstacles [(x, y, visible)]

# Set motor limits
BP.set_motor_limits(BP.PORT_B, DEFAULT_POWER)  # Left wheel
BP.set_motor_limits(BP.PORT_C, DEFAULT_POWER - POWER_CORRECTION)  # Right wheel


### --- HELPER FUNCTIONS --- ###

def detect_obstacles():
    """
    Captures an image, detects red blobs (obstacles), and converts (u, v) to (x, y) using homography.
    Updates the global `barriers` list.
    """
    global barriers

    # Capture image
    img = picam2.capture_array()
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    # Define red color range
    lower_red1, upper_red1 = np.array([0, 50, 50]), np.array([10, 255, 255])
    lower_red2, upper_red2 = np.array([170, 50, 50]), np.array([180, 255, 255])
    mask1, mask2 = cv2.inRange(hsv, lower_red1, upper_red1), np.inRange(hsv, lower_red2, upper_red2)
    mask = mask1 + mask2

    # Detect blobs
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 4, cv2.CV_32F)

    new_barriers = []
    for i in range(1, num_labels):  # Ignore background (label 0)
        u, v = centroids[i]
        # Convert (u, v) to (x, y) using homography
        pixel_vec = np.array([u, v, 1])
        world_vec = np.dot(H_inv, pixel_vec)
        x_world, y_world = world_vec[0] / world_vec[2], world_vec[1] / world_vec[2]

        # Only add obstacles within a reasonable range
        if abs(x_world) < 3.0 and abs(y_world) < 3.0:
            new_barriers.append([x_world, y_world, 1])  # 1 means "seen"

    barriers = new_barriers  # Update obstacle list


def predict_position(vL, vR, x, y, theta, deltat):
    """
    Predicts the robot's future position based on left and right wheel speeds.
    Uses differential drive motion equations.
    """
    if vL == vR:  # Moving straight
        x_new = x + vL * deltat * math.cos(theta)
        y_new = y + vL * deltat * math.sin(theta)
        theta_new = theta
    elif vL == -vR:  # Rotating in place
        x_new, y_new, theta_new = x, y, theta + ((vR - vL) * deltat / W)
    else:  # General curved motion
        R = W / 2.0 * (vR + vL) / (vR - vL)
        deltatheta = (vR - vL) * deltat / W
        x_new = x + R * (math.sin(deltatheta + theta) - math.sin(theta))
        y_new = y - R * (math.cos(deltatheta + theta) - math.cos(theta))
        theta_new = theta + deltatheta

    return x_new, y_new, theta_new


def calculate_closest_obstacle_distance(x, y):
    """
    Returns the distance to the nearest detected obstacle.
    """
    closest_dist = float("inf")
    for bx, by, visible in barriers:
        if visible:  # Only check detected obstacles
            d = math.sqrt((bx - x) ** 2 + (by - y) ** 2)
            dist = d - BARRIERRADIUS - ROBOTRADIUS
            closest_dist = min(closest_dist, dist)
    return closest_dist


### --- MAIN CONTROL LOOP (DWA PLANNING) --- ###
while True:
    ## **Step 1: Detect obstacles using the camera** ##
    detect_obstacles()

    ## **Step 2: Plan motion using DWA**
    best_benefit = -100000
    valid_action_found = False
    vL_possible_array = (vL - MAXACCELERATION * dt, vL, vL + MAXACCELERATION * dt)
    vR_possible_array = (vR - MAXACCELERATION * dt, vR, vR + MAXACCELERATION * dt)

    for vL_possible in vL_possible_array:
        for vR_possible in vR_possible_array:
            if abs(vL_possible) <= MAXVELOCITY and abs(vR_possible) <= MAXVELOCITY:
                distance_to_obstacle = calculate_closest_obstacle_distance(x, y)
                distance_forward = (vL_possible + vR_possible) / 2  # Forward movement

                benefit = FORWARDWEIGHT * distance_forward - OBSTACLEWEIGHT * max(0, SAFEDIST - distance_to_obstacle)

                if benefit > best_benefit:
                    vL_chosen, vR_chosen, best_benefit = vL_possible, vR_possible, benefit
                    valid_action_found = True

    ## **Step 3: If no valid movement found, turn left or right**
    if not valid_action_found:
        print("No clear path ahead! Turning...")
        vL, vR = -TURN_VELOCITY, TURN_VELOCITY  # Rotate in place
    else:
        vL, vR = vL_chosen, vR_chosen

    ## **Step 4: Execute chosen movement**
    BP.set_motor_dps(BP.PORT_B, vL * 360 / (2 * math.pi * ROBOTRADIUS))
    BP.set_motor_dps(BP.PORT_C, vR * 360 / (2 * math.pi * ROBOTRADIUS))  # Right wheel correction

    ## **Step 5: Update odometry and wait**
    x, y, theta = predict_position(vL, vR, x, y, theta, dt)
    time.sleep(dt)
