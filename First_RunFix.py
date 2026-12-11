from peripherals_client import PeripheralsClient, PeripheralsApiError 
import numpy as np
import matplotlib.pyplot as plt
import cv2 as cv
import math
import time

# ============================================================
# CONFIGURATION (all distances in meters)
# ============================================================
SERVER_URL = "http://192.168.1.10:8000"

# Sensor locations
SENSOR1_X, SENSOR1_Y = 1.11, 0.45
SENSOR2_X, SENSOR2_Y = 1.91, 0.45

# How far before sensor 1 the robot stops (so it gets close, not exact)
APPROACH_OFFSET = 0.05

# First move (angle = pi)
POS1_X = 0.95
POS1_Y = 0.50
POS1_THETA = math.pi

# Second move (angle = 3pi/2), stops just before sensor 1
POS2_X = SENSOR1_X - APPROACH_OFFSET
POS2_Y = SENSOR1_Y
POS2_THETA = 3 * math.pi / 2

# Return destination and heading
HOME_X, HOME_Y = 0.725, 1.72
RETURN_THETA = math.pi / 2

# Step size each time the robot moves slightly (toward sensor 2)
STEP_X = 0.03
STEP_Y = 0.0

# Detection distance used for BOTH ultrasonic sensors (cm)
DETECTION_DISTANCE_CM = 0.45

# Buzzer duration (seconds)
BUZZER_SECONDS = 2

# Maximum steps per sensor loop
MAX_STEPS = 4

# Camera calibration: matching image pixels and field positions in meters
CAMERA_PIXELS = np.float32([[0, 1040], [0, 0], [1750, 1040], [1750, 0]])
FIELD_METERS = np.float32([[0, 0], [0, 2.50], [4.00, 0], [4.00, 2.50]])
PIXEL_TO_FIELD = cv.getPerspectiveTransform(CAMERA_PIXELS, FIELD_METERS)

# Red circle (HSV)
RED_LOW_1, RED_HIGH_1 = (0, 120, 70), (10, 255, 255)
RED_LOW_2, RED_HIGH_2 = (170, 120, 70), (179, 255, 255)
MIN_RED_AREA = 100
MAX_CIRCLE_ATTEMPTS = 3
CENTER_TOLERANCE = 0.04
MIN_CIRCLE_CORRECTION_METERS = 0.10

# Blue marker on top of the robot (HSV), tweak if not picked up
BLUE_LOW, BLUE_HIGH = (100, 120, 70), (130, 255, 255)
MIN_BLUE_AREA = 100  # pixels

# Parallax correction for the raised marker (m), measure once and set
MARKER_OFFSET_X = 0.0
MARKER_OFFSET_Y = 0.0

# Pause after each movement command before checking sensors or taking another picture
MOVE_SETTLE_SECONDS = 2

# ============================================================
# HELPERS
# ============================================================
coordinate_id = 0
current_x = 0.0
current_y = 0.0
current_theta = 0.0


def move_robot(x, y, theta):
    global coordinate_id, current_x, current_y, current_theta
    coordinate_id += 1
    client.send_coordinates(coordinate_id, x, y, theta)
    current_x, current_y, current_theta = x, y, theta
    time.sleep(MOVE_SETTLE_SECONDS)


def step_robot(direction=1):
    """direction = +1 toward sensor 2, -1 back toward sensor 1."""
    move_robot(current_x + direction * STEP_X, current_y + direction * STEP_Y, current_theta)


def object_detected(sensor_id):
    try:
        reading = client.read_ultrasonic(sensor_id)
        return reading.distance_cm <= DETECTION_DISTANCE_CM
    except PeripheralsApiError:
        return False


def move_until_detected(sensor_id, direction=1):
    for _ in range(MAX_STEPS):
        if object_detected(sensor_id):
            return True
        step_robot(direction)
    print("Car was not found.")
    return False

def capture_hsv():
    image = np.ascontiguousarray(client.capture_image().to_numpy(), dtype=np.uint8)
    return cv.cvtColor(image, cv.COLOR_RGB2HSV)


def pixel_to_meters(x, y):
    point = np.float32([[[x, y]]])
    field_point = cv.perspectiveTransform(point, PIXEL_TO_FIELD)[0][0]
    return float(field_point[0]), float(field_point[1])


def largest_blob(hsv, color_ranges, min_area):
    mask = None
    for low, high in color_ranges:
        part = cv.inRange(hsv, low, high)
        mask = part if mask is None else mask | part

    contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None
    largest = max(contours, key=cv.contourArea)
    return largest if cv.contourArea(largest) >= min_area else None


def find_red_circle_with_radius(hsv):
    """Returns ((x, y), radius) in meters, or (None, None)."""
    contour = largest_blob(hsv, [(RED_LOW_1, RED_HIGH_1), (RED_LOW_2, RED_HIGH_2)], MIN_RED_AREA)
    if contour is None:
        return None, None
    field_contour = cv.perspectiveTransform(contour.astype(np.float32), PIXEL_TO_FIELD)
    (x, y), radius = cv.minEnclosingCircle(field_contour)
    return (x, y), radius


def find_blue_marker(hsv):
    """Returns the marker's (x, y) in meters, or None."""
    contour = largest_blob(hsv, [(BLUE_LOW, BLUE_HIGH)], MIN_BLUE_AREA)
    if contour is None:
        return None
    m = cv.moments(contour)
    if m["m00"] == 0:
        return None
    x, y = pixel_to_meters(m["m10"] / m["m00"], m["m01"] / m["m00"])
    return x + MARKER_OFFSET_X, y + MARKER_OFFSET_Y


def go_to_circle():
    hsv = capture_hsv()
    circle_center, circle_radius = find_red_circle_with_radius(hsv)
    marker = find_blue_marker(hsv)
    if circle_center is None or circle_radius is None:
        client.set_buzzer(True, BUZZER_SECONDS)
        return False

    target_x, target_y = circle_center
    if marker is None:
        print("Robot marker not found; moving to the red circle coordinates.")
        marker_position = None
    else:
        marker_position = marker

    for _ in range(MAX_CIRCLE_ATTEMPTS):
        if marker_position is not None:
            circle_theta = heading_to(marker_position[0], marker_position[1],
                                      target_x, target_y)
        else:
            circle_theta = current_theta
        move_robot(target_x, target_y, circle_theta)
        marker = find_blue_marker(capture_hsv())
        if marker is None:
            continue

        marker_position = marker
        miss_x = circle_center[0] - marker[0]
        miss_y = circle_center[1] - marker[1]
        if math.hypot(miss_x, miss_y) <= CENTER_TOLERANCE:
            client.set_buzzer(True, BUZZER_SECONDS)
            return True

        miss_distance = math.hypot(miss_x, miss_y)
        correction_distance = max(miss_distance, MIN_CIRCLE_CORRECTION_METERS)
        correction_scale = correction_distance / miss_distance
        target_x += miss_x * correction_scale
        target_y += miss_y * correction_scale
    client.set_buzzer(True, BUZZER_SECONDS)
    return False

def heading_to(from_x, from_y, to_x, to_y):
    """Return the robot heading: +Y = 0, -X = pi/2, +X = 3pi/2."""
    return (math.atan2(to_y - from_y, to_x - from_x) - math.pi / 2) % (2 * math.pi)


def pass_gate(first_sensor, second_sensor, second_x, second_y, direction):
    """Search both sensors and complete gate actions even if detection fails."""
    move_until_detected(first_sensor, direction)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.open_gate()

    move_robot(second_x, second_y, current_theta)
    move_until_detected(second_sensor, direction)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.close_gate()
    return True


def return_home(after_gate_x, after_gate_y):
    move_robot(after_gate_x, after_gate_y, current_theta)
    move_robot(after_gate_x, after_gate_y, RETURN_THETA)

    # Sensor 2 opens the gate, sensor 1 closes it
    if not pass_gate(2, 1, SENSOR1_X + APPROACH_OFFSET, SENSOR1_Y, -1):
        return False

    move_robot(HOME_X, HOME_Y, heading_to(current_x, current_y, HOME_X, HOME_Y))
    return True

# ============================================================
# PART ONE
# ============================================================
client = PeripheralsClient(SERVER_URL)

client.acquire_session()


try:
    client.reset_robot()
    client.set_buzzer(True, BUZZER_SECONDS)

    move_robot(POS1_X, POS1_Y, POS1_THETA)

    move_robot(POS2_X, POS2_Y, POS1_THETA)

    move_robot(POS2_X, POS2_Y, POS2_THETA)

    move_until_detected(1)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.open_gate()

    move_robot(SENSOR2_X - APPROACH_OFFSET, SENSOR2_Y, current_theta)  # ADDED: jump near sensor 2

    move_until_detected(2)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.close_gate()
    after_gate_x, after_gate_y = current_x, current_y
    go_to_circle()

    return_home(after_gate_x, after_gate_y)
    client.set_buzzer(True, BUZZER_SECONDS)

finally:
    client.drop_session()