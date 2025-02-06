#!/usr/bin/env python
from __future__ import print_function  # Ensure Python 3 syntax compatibility
from __future__ import division

import time
import brickpi3  # Import BrickPi3 drivers

BP = brickpi3.BrickPi3()  # Initialize the BrickPi3

# Configure the ultrasonic sensor on PORT_1
BP.set_sensor_type(BP.PORT_1, BP.SENSOR_TYPE.NXT_ULTRASONIC)

def read_sonar():
    """Reads sonar distance and handles errors."""
    try:
        value = BP.get_sensor(BP.PORT_1)
        return value  # Returns distance in cm
    except brickpi3.SensorError as error:
        print("Sensor Error:", error)
        return None

def measure_distance(n=10):
    """Take `n` measurements and return the average distance with min/max values."""
    readings = []
    for _ in range(n):
        dist = read_sonar()
        if dist is not None:
            readings.append(dist)
        time.sleep(0.1)  # Wait 100ms between measurements

    if readings:
        avg_dist = sum(readings) / len(readings)
        min_dist = min(readings)
        max_dist = max(readings)
        print(f"Average Distance: {avg_dist:.2f} cm, Min: {min_dist} cm, Max: {max_dist} cm")
    else:
        print("No valid readings collected.")

try:
    while True:
        print("\nSONAR CALIBRATION MENU")
        print("1. Measure distance 10 times (average, min, max)")
        print("2. Measure at an angle (hold the sensor at different angles)")
        print("3. Check for systematic errors (test at 20cm, 40cm, 60cm, etc.)")
        print("4. Check garbage reading rate")
        print("5. Exit")
        choice = input("Select an option: ")

        if choice == "1":
            measure_distance()
        elif choice == "2":
            print("Hold the sensor at an angle and press Enter to start measurement.")
            input()
            measure_distance()
        elif choice == "3":
            for depth in [20, 40, 60, 80, 100]:  # Test fixed depths
                print(f"\nTesting at {depth} cm. Place the sensor correctly and press Enter.")
                input()
                measure_distance()
        elif choice == "4":
            print("Checking for garbage readings over 20 measurements...")
            garbage_count = 0
            for _ in range(20):
                dist = read_sonar()
                if dist is None or dist > 300:  # Assume readings above 300 cm are garbage
                    garbage_count += 1
                time.sleep(0.1)

            print(f"Garbage Readings: {garbage_count}/20 ({(garbage_count/20)*100:.2f}%)")
        elif choice == "5":
            print("Exiting calibration tool.")
            break
        else:
            print("Invalid choice. Please enter a number between 1 and 5.")

except KeyboardInterrupt:
    print("\nCalibration interrupted. Resetting BrickPi3...")
    BP.reset_all()
