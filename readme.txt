# Sun Founder Peripherals API

This FastAPI app runs on a Raspberry Pi and provides HTTP access to a USB camera, two ultrasonic sensors, an active buzzer, and a servo gate.

## Setup and run

From the project folder on Raspberry Pi OS, install the GPIO build dependencies and create a virtual environment:

```bash
sudo apt update
sudo apt install python3-venv python3-dev swig liblgpio-dev
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Start the API so other devices on the network can reach it:

```bash
python -m uvicorn backend.main:app --host 0.0.0.0 --port 8000
```

Open `http://<pi-ip>:8000/docs` to see and use the API.

## Client library

The dependency-free Python API client is in [`frontend/`](frontend/). Install it with `python -m pip install ./frontend`; see [frontend/README.md](frontend/README.md) for all methods.

```python
from peripherals_client import PeripheralsClient

client = PeripheralsClient("http://<pi-ip>:8000")
client.acquire_session()
try:
    reading = client.read_ultrasonic(1)
    print(f"Distance: {reading.distance_cm} cm")

    capture = client.capture_image()
    print(f"RGB: {len(capture.image_buffer)} bytes; shape: {capture.shape}")
finally:
    client.drop_session()
```

## Hardware connections

Pin numbers below use **BCM GPIO numbering**, not the physical header pin numbers.

| Hardware | Connect to BCM GPIO | Notes |
| --- | --- | --- |
| Active buzzer | 17 | Use the buzzer's transistor driver circuit. |
| Gate servo signal | 18 | Use a suitable servo power supply and connect its ground to Pi ground. |
| Ultrasonic sensor 1 | Trigger 23, echo 24 | Keep the echo signal at or below 3.3 V. |
| Ultrasonic sensor 2 | Trigger 5, echo 6 | Keep the echo signal at or below 3.3 V. |
| USB camera | Pi USB port | The app discovers USB cameras automatically. |

Use a voltage divider or level shifter if an ultrasonic sensor's echo output is 5 V. Check the wiring against your kit's [active buzzer](https://docs.sunfounder.com/projects/raphael-kit/en/latest/python_pi5/pi5_1.2.1_active_buzzer_python.html), [servo](https://docs.sunfounder.com/projects/raphael-kit/en/latest/python_pi5/pi5_1.3.2_servo_python.html), and [ultrasonic sensor](https://docs.sunfounder.com/projects/raphael-kit/en/latest/python_pi5/pi5_2.2.8_ultrasonic_sensor_module_python.html) instructions. Connect module grounds to Pi ground.

The pin assignments are hardcoded in [hw_buzzer.py](backend/hardware/hw_buzzer.py), [hw_servo.py](backend/hardware/hw_servo.py), and [hw_ultrasonic.py](backend/hardware/hw_ultrasonic.py). If you change the wiring, update the matching pin value there. Gate open moves the servo to its midpoint (about 90 degrees) and close moves it to its minimum position; swap those positions in `hw_servo.py` if the gate moves in the opposite direction.

## Session routes

| Request | Action |
| --- | --- |
| `POST /sessions/acquire` | Acquire the session for the requesting client IP if it is available. |
| `DELETE /sessions/drop` | Release the session owned by the requesting client IP. |

Acquire a session before using peripheral routes. Only the owning client IP can use them. The session expires after two minutes without an authorized API call; each call restarts the idle timer when it finishes. Once it expires, the client must acquire a new session before using the peripherals again.

## Peripheral routes

| Request | Action |
| --- | --- |
| `GET /pictures/capture` | Capture an RGB buffer, returned as base64 JSON data with shape, dtype, and color format. |
| `GET /sensors/ultrasonic/1` or `/2` | Read the selected sensor in centimeters. |
| `PUT /buzzer` with `{"active": true, "duration_seconds": 5}` | Turn on the active buzzer for five seconds, then turn it off automatically. |
| `PUT /buzzer` with `{"active": true}` or `{"active": false}` | Turn the active buzzer on or off until another command changes its state. |
| `POST /gate/open` | Open the gate. |
| `POST /gate/close` | Close the gate. |
| `POST /robot/coordinates` with `{"id": 1, "x": 1.0, "y": 2.0, "theta": 0.0}` | Write the coordinates to the server Pi's `MoveRobotXY.txt` command file. |
| `POST /robot/reset` | Write the server-configured reset pose to the command file. |

Robot commands write the flag `coordinate_id` on the first line and `x,y,theta` on the second line:

```text
1
1.0,2.0,0.0
```

The camera response includes only `image_buffer_base64` and its metadata; no JPEG is returned. Decode the RGB buffer from base64 and reshape it using `image_buffer_shape`; its dtype is `uint8` and color format is `RGB`.

For timed buzzer activation, `duration_seconds` must be greater than 0 and at most 120. Sending a new buzzer command cancels the previous automatic shutoff. Omit `duration_seconds` when turning the buzzer off.



## Ultrasonic sensors

The API supports two ultrasonic sensors (IDs 1 and 2).
Distance measurements are returned in centimeters,
rounded to two decimal places.

Acquire a session before requesting a sensor reading.

### Example response

Request: `GET /sensors/ultrasonic/1`

```json
{
    "status": "success",
    "data": {
        "sensor_id": 1,
        "distance_cm": 15.4
    },
    "error": null
}
```

### Response codes

| Code | Description |
| --- | --- |
| 200 | Distance successfully retrieved. |
| 401 | Client does not own the active session. |
| 404 | Invalid sensor ID. |
| 503 | Sensor unavailable or unable to provide a reading. |

### Software testing

Two test scripts are provided to validate the ultrasonic API
without requiring physical sensors.

With the API running on localhost without GPIO hardware:

```bash
python test_ultrasonic.py
```

Stop the server before running the simulated distance tests:

```bash
python test_ultrasonic_mock.py
```

Both scripts validate session authorization, error handling,
and simulated distance responses. All nine software tests
passed during local validation.

Physical sensor accuracy and interference between sensors
require separate hardware testing.
