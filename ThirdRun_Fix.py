from peripherals_client import PeripheralsClient, PeripheralsApiError
import numpy as np
import cv2 as cv
import math
import os
import time

# ============================================================
# CONFIGURATION (distances in meters)
# ============================================================
SERVER_URL = "http://192.168.1.10:8000"

# Heading convention: 0 = +Y, pi/2 = -X, pi = -Y, 3pi/2 = +X
FACE_NEG_X = math.pi / 2
FACE_NEG_Y = math.pi
FACE_POS_X = 3 * math.pi / 2

SENSOR1_X, SENSOR1_Y = 1.11, 0.45
SENSOR2_X, SENSOR2_Y = 1.91, 0.45
APPROACH_OFFSET = 0.05

POS1_X, POS1_Y, POS1_THETA = 0.95, 0.50, FACE_NEG_Y
POS2_X, POS2_Y = SENSOR1_X - APPROACH_OFFSET, SENSOR1_Y
POS2_THETA = FACE_POS_X

HOME_X, HOME_Y = 0.725, 1.72
RETURN_THETA = FACE_NEG_X

STEP_X = 0.03
STEP_Y = 0.0
MAX_STEPS = 4

DETECTION_DISTANCE_CM = 10.0  # measure with the car in front of a sensor
BUZZER_SECONDS = 2

# Camera calibration: CAMERA_PIXELS are the field's inside corners in the image,
# same order as FIELD_METERS. Replace with the real corner pixels.
CALIBRATION_FILE = "pixel_to_field.npy"
FIELD_WIDTH, FIELD_HEIGHT = 4.00, 2.50
FIELD_METERS = np.float32([[0, 0], [0, FIELD_HEIGHT], [FIELD_WIDTH, 0], [FIELD_WIDTH, FIELD_HEIGHT]])
CAMERA_PIXELS = np.float32([
    [0, 1040],     # bottom-left
    [0, 0],        # top-left
    [1750, 1040],  # bottom-right
    [1750, 0],     # top-right
])

if os.path.exists(CALIBRATION_FILE):
    PIXEL_TO_FIELD = np.load(CALIBRATION_FILE)
else:
    PIXEL_TO_FIELD = cv.getPerspectiveTransform(CAMERA_PIXELS, FIELD_METERS)
FIELD_TO_PIXEL = np.linalg.inv(PIXEL_TO_FIELD)

SAVE_DEBUG_IMAGES = True

# Red circle (HSV)
RED_LOW_1, RED_HIGH_1 = (0, 120, 70), (10, 255, 255)
RED_LOW_2, RED_HIGH_2 = (170, 120, 70), (179, 255, 255)
MIN_RED_AREA = 100
MAX_CIRCLE_ATTEMPTS = 3
CENTER_TOLERANCE = 0.04

# Robot's blue tape (HSV); size/shape filters separate it from the field's blue tape
BLUE_LOW, BLUE_HIGH = (100, 120, 70), (130, 255, 255)
MIN_BLUE_AREA = 100    # pixels
MAX_BLUE_AREA = 4000   # pixels
MAX_BLUE_ASPECT = 4.0
MIN_BLUE_FILL = 0.45
MAX_MARKER_JUMP = 0.6
MARKER_OFFSET_X = 0.0
MARKER_OFFSET_Y = 0.0

# Nav2: set these to match your nav2 params
WALL_MARGIN = 0.25
NAV2_XY_TOLERANCE = 0.25

# Measure: time a 1 m drive and a full turn
MOVE_SETTLE_SECONDS = 1.0
ROBOT_SPEED_MPS = 0.15
ROBOT_TURN_RAD_PER_S = 1.0

CAMERA_CHECK_ONLY = False  # True = save a camera-check image, then continue the run

# ============================================================
# HELPERS
# ============================================================
coordinate_id = 0
current_x = 0.0
current_y = 0.0
current_theta = 0.0
debug_count = 0


def heading_to(from_x, from_y, to_x, to_y):
    return (math.atan2(to_y - from_y, to_x - from_x) - math.pi / 2) % (2 * math.pi)


def angle_diff(a, b):
    d = (a - b) % (2 * math.pi)
    return min(d, 2 * math.pi - d)


def keep_off_walls(x, y):
    safe_x = min(max(x, WALL_MARGIN), FIELD_WIDTH - WALL_MARGIN)
    safe_y = min(max(y, WALL_MARGIN), FIELD_HEIGHT - WALL_MARGIN)
    if (safe_x, safe_y) != (x, y):
        print(f"Goal ({x:.2f}, {y:.2f}) too close to a wall, using ({safe_x:.2f}, {safe_y:.2f}).")
    return safe_x, safe_y


def move_robot(x, y, theta):
    global coordinate_id, current_x, current_y, current_theta
    x, y = keep_off_walls(x, y)
    distance = math.hypot(x - current_x, y - current_y)
    if 0 < distance < NAV2_XY_TOLERANCE:
        print(f"Move of {distance * 100:.0f} cm is under Nav2's goal tolerance; the robot may not move.")
    turn = angle_diff(theta, current_theta)

    coordinate_id += 1
    client.send_coordinates(coordinate_id, x, y, theta)
    current_x, current_y, current_theta = x, y, theta
    time.sleep(MOVE_SETTLE_SECONDS + distance / ROBOT_SPEED_MPS + turn / ROBOT_TURN_RAD_PER_S)


def step_robot(direction=1):
    """direction = +1 toward sensor 2, -1 toward sensor 1."""
    move_robot(current_x + direction * STEP_X, current_y + direction * STEP_Y, current_theta)


def object_detected(sensor_id):
    try:
        reading = client.read_ultrasonic(sensor_id)
        print(f"Sensor {sensor_id}: {reading.distance_cm:.1f} cm")
        return reading.distance_cm <= DETECTION_DISTANCE_CM
    except PeripheralsApiError as error:
        print(f"Sensor {sensor_id} read failed: {error}")
        return False


def move_until_detected(sensor_id, direction=1):
    for step in range(MAX_STEPS + 1):
        if object_detected(sensor_id):
            return True
        if step < MAX_STEPS:
            step_robot(direction)
    print(f"Car was not found at sensor {sensor_id}.")
    return False


def capture_hsv():
    image = np.ascontiguousarray(client.capture_image().to_numpy(), dtype=np.uint8)
    return cv.cvtColor(image, cv.COLOR_RGB2HSV)


def pixel_to_meters(x, y):
    point = np.float32([[[x, y]]])
    field_point = cv.perspectiveTransform(point, PIXEL_TO_FIELD)[0][0]
    return float(field_point[0]), float(field_point[1])


def field_to_pixel(x, y):
    point = np.float32([[[x, y]]])
    px, py = cv.perspectiveTransform(point, FIELD_TO_PIXEL)[0][0]
    return int(round(px)), int(round(py))


def inside_field(x, y, margin=0.05):
    return -margin <= x <= FIELD_WIDTH + margin and -margin <= y <= FIELD_HEIGHT + margin


def save_debug_image(hsv, circle_center=None, circle_radius=None, marker=None, label="view"):
    """Green = calibrated field outline and 0.5 m grid; it should sit on the inside of the walls."""
    global debug_count
    if not SAVE_DEBUG_IMAGES:
        return
    view = cv.cvtColor(hsv, cv.COLOR_HSV2BGR)

    for gx in np.arange(0.5, FIELD_WIDTH, 0.5):
        cv.line(view, field_to_pixel(gx, 0), field_to_pixel(gx, FIELD_HEIGHT), (0, 160, 0), 1)
    for gy in np.arange(0.5, FIELD_HEIGHT, 0.5):
        cv.line(view, field_to_pixel(0, gy), field_to_pixel(FIELD_WIDTH, gy), (0, 160, 0), 1)
    corners = [(0, 0), (FIELD_WIDTH, 0), (FIELD_WIDTH, FIELD_HEIGHT), (0, FIELD_HEIGHT)]
    outline = np.array([field_to_pixel(x, y) for x, y in corners], dtype=np.int32)
    cv.polylines(view, [outline], True, (0, 255, 0), 3)

    if circle_center is not None:
        cx, cy = field_to_pixel(*circle_center)
        edge = field_to_pixel(circle_center[0] + circle_radius, circle_center[1])
        cv.circle(view, (cx, cy), max(3, abs(edge[0] - cx)), (0, 0, 255), 2)
        cv.putText(view, f"circle ({circle_center[0]:.2f}, {circle_center[1]:.2f})",
                   (cx + 10, cy - 10), cv.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    if marker is not None:
        mx, my = field_to_pixel(*marker)
        cv.drawMarker(view, (mx, my), (255, 0, 0), cv.MARKER_CROSS, 30, 3)
        cv.putText(view, f"robot ({marker[0]:.2f}, {marker[1]:.2f})",
                   (mx + 10, my + 30), cv.FONT_HERSHEY_SIMPLEX, 0.8, (255, 0, 0), 2)

    debug_count += 1
    cv.imwrite(f"debug_{debug_count:02d}_{label}.png", view)
    cv.imwrite(f"debug_{debug_count:02d}_blue_mask.png", cv.inRange(hsv, BLUE_LOW, BLUE_HIGH))


def find_red_circle_with_radius(hsv):
    """Returns ((x, y), radius) in meters, or (None, None)."""
    mask = cv.inRange(hsv, RED_LOW_1, RED_HIGH_1) | cv.inRange(hsv, RED_LOW_2, RED_HIGH_2)
    contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, None
    contour = max(contours, key=cv.contourArea)
    if cv.contourArea(contour) < MIN_RED_AREA:
        return None, None
    field_contour = cv.perspectiveTransform(contour.astype(np.float32), PIXEL_TO_FIELD)
    (x, y), radius = cv.minEnclosingCircle(field_contour)
    if not inside_field(x, y):
        return None, None
    return (x, y), radius


def find_blue_marker(hsv, expected=None):
    """Returns the robot's tape (x, y) in meters, or None."""
    mask = cv.inRange(hsv, BLUE_LOW, BLUE_HIGH)
    contours, _ = cv.findContours(mask, cv.RETR_EXTERNAL, cv.CHAIN_APPROX_SIMPLE)

    candidates = []
    for contour in contours:
        pixels = cv.contourArea(contour)
        if not (MIN_BLUE_AREA <= pixels <= MAX_BLUE_AREA):
            continue
        (cx, cy), (w, h), _ = cv.minAreaRect(contour)
        if min(w, h) < 1:
            continue
        if max(w, h) / min(w, h) > MAX_BLUE_ASPECT or pixels / (w * h) < MIN_BLUE_FILL:
            continue
        x, y = pixel_to_meters(cx, cy)
        if inside_field(x, y):
            candidates.append((x, y, pixels))

    if expected is not None:
        candidates = [c for c in candidates
                      if math.hypot(c[0] - expected[0], c[1] - expected[1]) <= MAX_MARKER_JUMP]
    if not candidates:
        print("Robot tape not found.")
        return None

    x, y, _ = max(candidates, key=lambda c: c[2])
    return x + MARKER_OFFSET_X, y + MARKER_OFFSET_Y


def go_to_circle():
    hsv = capture_hsv()
    circle_center, circle_radius = find_red_circle_with_radius(hsv)
    marker = find_blue_marker(hsv, expected=(current_x, current_y))
    save_debug_image(hsv, circle_center, circle_radius, marker, "before_circle")
    if circle_center is None:
        print("Camera could not find the red circle; continuing without the circle approach.")
        client.set_buzzer(True, BUZZER_SECONDS)
        return False

    target_x, target_y = circle_center
    if marker is None:
        print("Robot tape not found; moving to the red circle coordinates.")
        circle_theta = current_theta
    else:
        circle_theta = heading_to(marker[0], marker[1], target_x, target_y)

    for _ in range(MAX_CIRCLE_ATTEMPTS):
        move_robot(target_x, target_y, circle_theta)
        hsv = capture_hsv()
        marker = find_blue_marker(hsv, expected=(target_x, target_y))
        save_debug_image(hsv, circle_center, circle_radius, marker, "attempt")
        if marker is None:
            continue

        miss_x = circle_center[0] - marker[0]
        miss_y = circle_center[1] - marker[1]
        miss = math.hypot(miss_x, miss_y)
        print(f"Off the circle's center by {miss * 100:.1f} cm")
        if miss <= CENTER_TOLERANCE:
            client.set_buzzer(True, BUZZER_SECONDS)
            return True

        target_x += miss_x
        target_y += miss_y

    client.set_buzzer(True, BUZZER_SECONDS)
    return False


def pass_gate(first_sensor, second_sensor, second_x, second_y, direction):
    move_until_detected(first_sensor, direction)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.open_gate()

    move_robot(second_x, second_y, current_theta)
    move_until_detected(second_sensor, direction)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.close_gate()


def return_home(after_gate_x, after_gate_y):
    move_robot(after_gate_x, after_gate_y, heading_to(current_x, current_y, after_gate_x, after_gate_y))
    move_robot(after_gate_x, after_gate_y, RETURN_THETA)
    move_robot(SENSOR2_X + APPROACH_OFFSET, SENSOR2_Y, RETURN_THETA)

    # Sensor 2 opens the gate, sensor 1 closes it
    pass_gate(2, 1, SENSOR1_X + APPROACH_OFFSET, SENSOR1_Y, -1)

    move_robot(HOME_X, HOME_Y, heading_to(current_x, current_y, HOME_X, HOME_Y))


# ============================================================
# MAIN
# ============================================================
client = PeripheralsClient(SERVER_URL)
client.acquire_session()

try:
    if CAMERA_CHECK_ONLY:
        hsv = capture_hsv()
        center, radius = find_red_circle_with_radius(hsv)
        save_debug_image(hsv, center, radius, find_blue_marker(hsv), "camera_check")

    client.reset_robot()
    client.set_buzzer(True, BUZZER_SECONDS)

    move_robot(POS1_X, POS1_Y, POS1_THETA)
    move_robot(POS2_X, POS2_Y, POS1_THETA)
    move_robot(POS2_X, POS2_Y, POS2_THETA)

    move_until_detected(1)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.open_gate()

    move_robot(SENSOR2_X - APPROACH_OFFSET, SENSOR2_Y, current_theta)
    move_until_detected(2)
    client.set_buzzer(True, BUZZER_SECONDS)
    client.close_gate()
    after_gate_x, after_gate_y = current_x, current_y

    go_to_circle()

    return_home(after_gate_x, after_gate_y)
    client.set_buzzer(True, BUZZER_SECONDS)

finally:
    client.drop_session()