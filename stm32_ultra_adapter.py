import re
import socket
import threading
import time
import math


STM32_BAUD = 250000
STM32_SENSOR_COUNT = 4
STM32_ROWS = 4
STM32_COLS = 4
STM32_MOTOR_COUNT = 8
STM32_DUTY_MAX = 999.0
STM32_FORCE_MAX = 4095.0
STM32_SENSOR_ANGLES_DEGREES = (0.0, 90.0, 180.0, 270.0)
STM32_MOTOR_TARGET_SENSORS = (2, 1, 4, 1, 3, 4, 3, 4)
STM32_MOTOR_TARGET_ZONES = (13, 7, 4, 10, 7, 10, 10, 7)


def looks_like_stm32_line(line):
    stripped = line.strip()
    return stripped.startswith("cm,") or stripped.startswith(("ultrasonics,", "format,"))


def parse_stm32_ultra_line(line, rows=STM32_ROWS, cols=STM32_COLS):
    stripped = line.strip()
    if stripped.startswith(("ultrasonics,", "format,")):
        raise ValueError("status line")

    parts = [part.strip() for part in stripped.split(",")]
    if len(parts) < 27 or parts[0] != "cm":
        raise ValueError("not stm32 ultra line")

    try:
        values = [int(part) for part in parts[1:27]]
    except ValueError as exc:
        raise ValueError("bad stm32 numeric value") from exc

    distances = values[0:4]
    motor_enabled = values[6]
    imu_status = values[9]
    ax, ay, az, gx, gy, gz = values[11:17]
    duties = values[17:25]
    force_raw = values[25]

    panels = [_distance_panel(distance, rows, cols) for distance in distances]
    duty_values = [float(duty if motor_enabled else 0) for duty in duties]
    target_sensor_values = [float(value) for value in STM32_MOTOR_TARGET_SENSORS]
    target_zone_values = [float(value) for value in STM32_MOTOR_TARGET_ZONES]
    imu_values = [1.0 if imu_status == 0 else 0.0, float(ax), float(ay), float(az), float(gx), float(gy), float(gz), 0.0]
    pressure_values = [
        float(force_raw),
        float(force_raw) * 3300.0 / STM32_FORCE_MAX,
        1.0 if force_raw > 300 else 0.0,
        0.0,
        0.0,
        0.0,
        1.0,
        float(values[4]),   # encoder
        float(values[5]),   # button
        float(motor_enabled),
        float(values[7]),   # motor strength percent
        float(values[8]),   # filter mode
        float(imu_status),
        float(values[10]),  # WHO_AM_I
    ]

    return panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values


def parse_stm32_calibration_line(line, frame_number=0):
    panels, _duties, _target_sensors, _target_zones, _imu, _pressure = parse_stm32_ultra_line(line)
    distances_mm = []
    for panel in panels:
        for row in panel:
            distances_mm.extend(value * 10.0 for value in row)

    resolution = len(distances_mm)
    tick_ms = int(time.monotonic() * 1000)
    return {
        "frame": frame_number or tick_ms % 1000000,
        "tick_ms": tick_ms,
        "resolution": resolution,
        "side": 8,
        "distance_mm": distances_mm,
        "target_status": [5.0 if value > 0 else 255.0 for value in distances_mm],
        "nb_target_detected": [1.0 if value > 0 else 0.0 for value in distances_mm],
        "signal_per_spad": [max(0.0, 2200.0 - value * 0.35) for value in distances_mm],
        "ambient_per_spad": [20.0 for _value in distances_mm],
        "range_sigma_mm": [12.0 if value > 0 else 0.0 for value in distances_mm],
        "reflectance": [35.0 if value > 0 else 0.0 for value in distances_mm],
    }


def _distance_panel(distance, rows, cols):
    if distance <= 0:
        return [[0.0 for _col in range(cols)] for _row in range(rows)]

    panel = []
    center_row = (rows - 1) / 2.0
    center_col = (cols - 1) / 2.0
    for row in range(rows):
        row_values = []
        for col in range(cols):
            spread = abs(row - center_row) + abs(col - center_col)
            row_values.append(max(0.0, float(distance) + spread * 1.5))
        panel.append(row_values)
    return panel


def numeric_values(line):
    return [float(item) for item in re.findall(r"[-+]?(?:\d*\.\d+|\d+)", line)]


def demo_stm32_frame(now=None):
    if now is None:
        now = time.time()

    distances = []
    for sensor in range(STM32_SENSOR_COUNT):
        phase = now * 0.75 + sensor * 1.45
        sweep = 92.0 + 58.0 * math.sin(phase)
        pulse = 28.0 * math.sin(now * 1.8 + sensor * 0.55)
        value = int(max(18.0, min(170.0, sweep + pulse)))
        if math.sin(now * 0.22 + sensor * 1.7) < -0.92:
            value = 0
        distances.append(value)

    encoder = int(62 + 34 * math.sin(now * 0.33))
    button = 1 if math.sin(now * 0.18) > 0.96 else 0
    motor_enabled = 1
    motor_strength = max(0, min(100, encoder))
    filter_mode = int((now / 4.0) % 5)
    imu_status = 0
    imu_id = 104
    ax = int(300 * math.sin(now * 0.7))
    ay = int(300 * math.cos(now * 0.53))
    az = int(16384 + 450 * math.sin(now * 0.41))
    gx = int(180 * math.sin(now * 0.9))
    gy = int(140 * math.cos(now * 0.8))
    gz = int(120 * math.sin(now * 0.62))

    haptics = []
    for motor, target_sensor in enumerate(STM32_MOTOR_TARGET_SENSORS):
        distance = distances[target_sensor - 1]
        if distance <= 15 or distance > 170:
            duty = 0
        else:
            duty = int((170 - distance) * STM32_DUTY_MAX / 155)
            duty = int(duty * motor_strength / 100)
        phase_on = (int(now * 1000) // max(80, 450 - duty // 3)) % 2 == 0
        haptics.append(duty if phase_on else 0)

    force = int(600 + 900 * max(0.0, math.sin(now * 0.95)))
    values = (
        distances
        + [encoder, button, motor_enabled, motor_strength, filter_mode, imu_status, imu_id]
        + [ax, ay, az, gx, gy, gz]
        + haptics
        + [force]
    )
    return "cm," + ",".join(str(value) for value in values)


class SocketLineReader(threading.Thread):
    def __init__(self, host, port, output_queue, stop_event):
        super().__init__(daemon=True)
        self.host = host
        self.port = port
        self.output_queue = output_queue
        self.stop_event = stop_event
        self.connection = None

    def run(self):
        try:
            self.connection = socket.create_connection((self.host, self.port), timeout=3.0)
            self.connection.settimeout(0.25)
            self.output_queue.put(("status", f"Connected to shared STM32 stream on {self.host}:{self.port}"))
        except OSError as exc:
            self.output_queue.put(("error", f"Could not connect to shared stream: {exc}"))
            return

        buffer = b""
        while not self.stop_event.is_set():
            try:
                chunk = self.connection.recv(4096)
            except socket.timeout:
                continue
            except OSError as exc:
                self.output_queue.put(("error", f"Shared stream failed: {exc}"))
                break

            if not chunk:
                break

            buffer += chunk
            while b"\n" in buffer:
                raw_line, buffer = buffer.split(b"\n", 1)
                line = raw_line.decode("utf-8", errors="replace").strip()
                if line:
                    self.output_queue.put(("line", line))

        self.close()
        self.output_queue.put(("status", "Shared stream disconnected"))

    def close(self):
        if self.connection is not None:
            try:
                self.connection.close()
            except OSError:
                pass
            self.connection = None
