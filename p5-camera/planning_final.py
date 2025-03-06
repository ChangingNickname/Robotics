import time
import datetime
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
BARRIERRADIUS = 0.02  # Obstacle size (meters)
SAFEDIST = 0.1  # Minimum safe distance from obstacles
W = 0.14  # distance between wheels (meters)
MAXVELOCITY = 0.4  # Max speed per wheel (m/s)
dt = 1.5  # Control loop time step
FORWARDWEIGHT = 1  # Encourage forward motion
OBSTACLEWEIGHT = 1 # Penalize risky movements
TURN_VELOCITY = 0.3  # Turning speed when stuck

# Motor power correction (ensures straight-line motion)
DEFAULT_POWER = 50  # Base power limit
POWER_CORRECTION = 1.46  # Right wheel needs less power to move straight

# Initial robot state
x, y, theta = 0.0, 0.0, 0.0  # Robot starts at (0,0) facing forward
vL, vR = 0.0, 0.0  # Initial wheel velocities

# Obstacle storage
barriers = []  # List of detected obstacles [(x, y)]

# Set motor limits
BP.set_motor_limits(BP.PORT_B, DEFAULT_POWER, 0.5)  # Left wheel
BP.set_motor_limits(BP.PORT_C, DEFAULT_POWER - POWER_CORRECTION, 0.5)  # Right wheel

white = (255,255,255)
font = cv2.FONT_HERSHEY_SIMPLEX 


### --- HELPER FUNCTIONS --- ###


def detect_obstacles():
    """
    Captures an image, detects red blobs (obstacles), and converts (u, v) to (x, y) using homography.
    Updates the global `barriers` list.
    """
    global barriers, x, y, theta

    # Capture image
    img = picam2.capture_array()
    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

    # Define red color range
    lower_red1, upper_red1 = np.array([0, 50, 50]), np.array([10, 255, 255])
    lower_red2, upper_red2 = np.array([170, 50, 50]), np.array([180, 255, 255])
    mask1, mask2 = cv2.inRange(hsv, lower_red1, upper_red1), cv2.inRange(hsv, lower_red2, upper_red2)
    mask = mask1 + mask2

    # Detect blobs
    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 4, cv2.CV_32F)

    new_barriers = []
    for i in range(1, num_labels):  # Ignore background (label 0)
        u, v = centroids[i]
        # Convert (u, v) to (x, y) using homography
        pixel_vec = np.array([u, v, 1])
        world_vec = np.dot(H_inv, pixel_vec)
        x_world, y_world = (world_vec[0] / world_vec[2]) / 100, (world_vec[1] / world_vec[2]) / 100

        # Only add obstacles within a reasonable range
        #if abs(x_world) < 3.0 and abs(y_world) < 3.0:
            
        # Extract the connected component statistics and centroid
        # Here you can get the limits of the blob if you need them
        area = stats[i, cv2.CC_STAT_AREA]
        # Print out the properties of blobs above a certain size
        if (area > 100) and abs(x_world) < 1.0 and abs(y_world) < 1.0:
            print([x_world, y_world])
            t_x = x + x_world*math.cos(theta)-y_world*math.sin(theta)
            t_y = y + y_world*math.cos(theta)+x_world*math.sin(theta)
            index = 0
            while index < len(barriers):
                old_x = barriers[index][0]
                old_y = barriers[index][1]
                if abs(old_x-t_x) < 0.15 and abs(old_y-t_y) < 0.15:
                    barriers.pop(index)
                else:
                    index += 1
            new_barriers.append([t_x, t_y])
            # print("Component", j, "area", area, "Centroid", cu, cv)
            #cuint = int(u)
            #cvint = int(v)
            # Draw a little circle to show each detected blob
            #img = cv2.circle(img, (cuint, cvint), 5, white, 3)
            # Also print its coordinates on the image!
            #pstring = "(" + str(x_world) + "," + str(y_world) + ")"
            #img = cv2.putText(img, pstring, (cuint + 8,cvint), font, 0.5, white, 1, cv2.LINE_AA)
            
    #cv2.imwrite("demo.jpg", img)
    #print("drawImg:" + "/home/pi/prac-files/demo.jpg")
    
    barriers += new_barriers  # Update obstacle list
    if len(barriers) >= 9:
        barriers = barriers[-9:]
    print(barriers)


def predict_position(vL, vR, deltat):
    """
    Predicts the robot's future position based on left and right wheel speeds.
    Uses differential drive motion equations.
    """
    global x, y, theta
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
    closest_dist = 10.0
    for bx, by in barriers:
        d = math.sqrt((bx - x) ** 2 + (by - y) ** 2)
        dist = d - BARRIERRADIUS
        closest_dist = min(closest_dist, dist)
    return closest_dist

### --- MAIN CONTROL LOOP (DWA PLANNING) --- ###
try:
    while True:
        #BP.set_motor_dps(BP.PORT_B, 0)
        #BP.set_motor_dps(BP.PORT_C, 0)
        ## **Step 1: Detect obstacles using the camera** ##
        detect_obstacles()

        ## **Step 2: Plan motion using DWA**
        best_benefit = 0
        valid_action_found = False
        for vL_possible in np.arange(0.2,MAXVELOCITY,0.015):
            for vR_possible in np.arange(0.2,MAXVELOCITY,0.015):
                if abs(vL_possible) <= MAXVELOCITY and abs(vR_possible) <= MAXVELOCITY:
                    bad = False
                    for t in np.arange(0.05, dt, 0.07):
                        x_pred, y_pred, theta_pred = predict_position(vL_possible, vR_possible, t)
                        distance_to_obstacle = calculate_closest_obstacle_distance(x_pred, y_pred)
                        if SAFEDIST >= distance_to_obstacle:
                            bad = True
                    if bad:
                        continue
                    distance_forward = x_pred - x
                    # How much we move forward in real world

                    #print("dist to obs", distance_to_obstacle
                    #istance_to_obstacle = calculate_closest_obstacle_distance(x, y)
                    #istance_forward = (vL_possible + vR_possible) / 2  # Forward movement

                    benefit = FORWARDWEIGHT * distance_forward - OBSTACLEWEIGHT * max(0, SAFEDIST - distance_to_obstacle)

                    if benefit > best_benefit:
                        vL_chosen, vR_chosen, best_benefit = vL_possible, vR_possible, benefit
                        valid_action_found = True
        print("benefit", best_benefit)
        ## **Step 3: If no valid movement found, turn left or right**
        if not valid_action_found:
            print("No clear path ahead! Turning...")
            if theta < 1:
                vL, vR = -TURN_VELOCITY, TURN_VELOCITY  # Rotate left in place
            else:
                vL, vR = TURN_VELOCITY, -TURN_VELOCITY  # Rotate right in place

        else:
            vL, vR = vL_chosen, vR_chosen

            
        print("left, ", vL, " right ", vR)
        
        x_pred, y_pred, newtheta = predict_position(vL, vR, 0.3)
        print("predicted x", x_pred)
        print("predicted y", y_pred)
        theta = newtheta
        print("new angle", theta*360/(2 *math.pi))
        x = x_pred
        y = y_pred
        BP.set_motor_limits(BP.PORT_C, 0, vL * 360 / (2 * math.pi * 0.0275))  # Left wheel
        BP.set_motor_limits(BP.PORT_B, 0, vR * 360 / (2 * math.pi * 0.0275))  # Right wheel
        BP.set_motor_position(BP.PORT_C, BP.get_motor_encoder(BP.PORT_C) + vL * 360 / (2 * math.pi * 0.0275) * 0.3*1.2)
        BP.set_motor_position(BP.PORT_B, BP.get_motor_encoder(BP.PORT_B) + vR * 360 / (2 * math.pi * 0.0275) * 0.3*1.2)
        time.sleep(0.3)
except KeyboardInterrupt:
    BP.reset_all()
