import argparse
import json
import math
import queue
import random
import re
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from gui_input_utils import parse_float_var, parse_int_var
from stm32_ultra_adapter import (
    STM32_BAUD,
    STM32_COLS,
    STM32_DUTY_MAX,
    STM32_MOTOR_COUNT,
    STM32_ROWS,
    STM32_SENSOR_ANGLES_DEGREES,
    STM32_SENSOR_COUNT,
    SocketLineReader,
    demo_stm32_frame,
    looks_like_stm32_line,
    parse_stm32_ultra_line,
)

PY313_SITE_PACKAGES = r"C:\Users\mtino\AppData\Local\Programs\Python\Python313\Lib\site-packages"
if PY313_SITE_PACKAGES not in sys.path:
    sys.path.append(PY313_SITE_PACKAGES)

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


SENSOR_COUNT = STM32_SENSOR_COUNT
ROWS = STM32_ROWS
COLS = STM32_COLS
SENSOR_VALUES_PER_FRAME = SENSOR_COUNT * ROWS * COLS
MOTOR_COUNT = STM32_MOTOR_COUNT
DUTY_VALUES_PER_FRAME = MOTOR_COUNT
TARGET_SENSOR_VALUES_PER_FRAME = MOTOR_COUNT
TARGET_ZONE_VALUES_PER_FRAME = MOTOR_COUNT
IMU_VALUES_PER_FRAME = 8
PRESSURE_VALUES_PER_FRAME = 7
BASE_VALUES_PER_FRAME = (
    SENSOR_VALUES_PER_FRAME
    + DUTY_VALUES_PER_FRAME
    + TARGET_SENSOR_VALUES_PER_FRAME
    + TARGET_ZONE_VALUES_PER_FRAME
    + IMU_VALUES_PER_FRAME
)
VALUES_PER_FRAME = BASE_VALUES_PER_FRAME + PRESSURE_VALUES_PER_FRAME

DUTY_MINIMUM = 0.0
DUTY_MAXIMUM = STM32_DUTY_MAX
ACCEL_COUNTS_PER_G = 8192.0
GYRO_COUNTS_PER_DPS = 65.5
GYRO_Z_DEADBAND_DPS = 1.5
VL53L5CX_MIN_RANGE_CM = 0.0
VL53L5CX_MAX_RANGE_CM = 300.0
VL53L5CX_SIDE_FOV_DEGREES = 45.0
SENSOR_ANGLES_DEGREES = (0.0, 270.0, 180.0, 90.0)
SENSOR_DIRECTIONS = ("RIGHT", "FRONT", "LEFT", "BACK")
SENSOR_COLORS = ("#2563eb", "#dc2626", "#facc15", "#16a34a")
MOTOR_ANGLES_DEGREES = (0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0)
MOTOR_SENSOR_MAP = (
    (1,),
    (0,),
    (3,),
    (0,),
    (2,),
    (3,),
    (2,),
    (3,),
)

PRESSURE_LOST_TIMEOUT_SECONDS = 1.0
DEFAULT_TRAIL_SECONDS = 5.0
DEFAULT_SAMPLE_SECONDS = 0.2
QUEUE_POLL_MS = 20
RENDER_MS = 50
DEMO_FRAME_MS = 100
MAX_QUEUE_MESSAGES_PER_TICK = 40
MAX_STORED_FRAMES = 60

BACKGROUND = "#ffffff"
INK = "#111827"
GRID = "#d1d5db"
GRID_LIGHT = "#eef2f7"
HAT_BLACK = "#111111"
HAT_DARK = "#050505"
HAT_MID = "#1f2933"
HAT_HIGHLIGHT = "#3a3a3a"


def com_sort_key(port_name):
    match = re.fullmatch(r"COM(\d+)", port_name.upper())
    if match:
        return int(match.group(1))
    return -1


class SerialReader(threading.Thread):
    def __init__(self, port, baudrate, output_queue, stop_event):
        super().__init__(daemon=True)
        self.port = port
        self.baudrate = baudrate
        self.output_queue = output_queue
        self.stop_event = stop_event
        self.connection = None

    def run(self):
        if serial is None:
            self.output_queue.put(("error", f"pyserial is not installed for {sys.executable}. Run: {sys.executable} -m pip install pyserial"))
            return

        try:
            self.connection = serial.Serial(self.port, self.baudrate, timeout=0.2)
            time.sleep(0.2)
            self.output_queue.put(("status", f"Connected to {self.port} at {self.baudrate} baud"))
        except serial.SerialException as exc:
            self.output_queue.put(("error", f"Could not open {self.port}: {exc}"))
            return

        while not self.stop_event.is_set():
            try:
                raw_line = self.connection.readline()
            except serial.SerialException as exc:
                self.output_queue.put(("error", f"Serial read failed: {exc}"))
                break

            if not raw_line:
                continue

            line = raw_line.decode("utf-8", errors="replace").strip()
            if line:
                self.output_queue.put(("line", line))

        self.close()
        self.output_queue.put(("status", "Disconnected"))

    def close(self):
        if self.connection and self.connection.is_open:
            try:
                self.connection.close()
            except serial.SerialException:
                pass


def parse_sensor_line(line):
    """Accepts JSON arrays/objects or plain numeric CSV/space-separated frames."""
    if looks_like_stm32_line(line):
        return parse_stm32_ultra_line(line, ROWS, COLS)

    if line.startswith(("SensorProject", "Starting VL53L5CX", "PC0 pressure", "Error_Handler")):
        raise ValueError("status line")

    try:
        payload = json.loads(line)
        values = values_from_json_payload(payload)
    except json.JSONDecodeError:
        values = [float(item) for item in re.findall(r"[-+]?(?:\d*\.\d+|\d+)", line)]

    if len(values) < BASE_VALUES_PER_FRAME:
        if re.search(r"[A-Za-z]", line):
            raise ValueError("status line")
        raise ValueError(f"Expected {BASE_VALUES_PER_FRAME} values, received {len(values)}")

    has_pressure_values = len(values) >= VALUES_PER_FRAME
    frame_length = VALUES_PER_FRAME if has_pressure_values else BASE_VALUES_PER_FRAME
    values = values[-frame_length:]
    sensor_values = values[:SENSOR_VALUES_PER_FRAME]
    duty_start = SENSOR_VALUES_PER_FRAME
    target_sensor_start = duty_start + DUTY_VALUES_PER_FRAME
    target_zone_start = target_sensor_start + TARGET_SENSOR_VALUES_PER_FRAME
    imu_start = target_zone_start + TARGET_ZONE_VALUES_PER_FRAME
    pressure_start = imu_start + IMU_VALUES_PER_FRAME
    duty_values = values[duty_start:target_sensor_start]
    target_sensor_values = values[target_sensor_start:target_zone_start]
    target_zone_values = values[target_zone_start:imu_start]
    imu_values = values[imu_start:pressure_start]
    pressure_values = (
        values[pressure_start:pressure_start + PRESSURE_VALUES_PER_FRAME]
        if has_pressure_values
        else [0.0] * PRESSURE_VALUES_PER_FRAME
    )

    panels = []
    index = 0
    for _ in range(SENSOR_COUNT):
        panel = []
        for _ in range(ROWS):
            panel.append(list(reversed(sensor_values[index:index + COLS])))
            index += COLS
        panels.append(panel)
    return panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values


def values_from_json_payload(payload):
    if isinstance(payload, dict):
        duty_key = next((key for key in ("duties", "duty", "motor_duties", "motorDuties", "motor_duty", "motorDuty", "pwm", "pwms", "motors", "motor_pwm", "motorPwm") if key in payload), None)
        target_sensor_key = next((key for key in ("target_sensors", "targetSensors", "target_sensor", "targetSensor", "sensor_targets", "sensorTargets", "targets") if key in payload), None)
        target_zone_key = next((key for key in ("target_zones", "targetZones", "target_zone", "targetZone", "zones", "zone") if key in payload), None)
        imu_key = next((key for key in ("imu", "imu_values", "imuValues", "mpu", "mpu6050", "mpu_6050", "gy521", "gy_521") if key in payload), None)
        pressure_key = next((key for key in ("pressure", "pressures", "pressure_values", "pressureValues", "pressure_sensors", "pressureSensors") if key in payload), None)
        for frame_key in ("values", "data", "frame"):
            if frame_key in payload:
                frame_values = flatten_numbers(payload[frame_key])
                if len(frame_values) < BASE_VALUES_PER_FRAME:
                    if duty_key is not None:
                        frame_values += flatten_numbers(payload[duty_key])
                    if target_sensor_key is not None:
                        frame_values += flatten_numbers(payload[target_sensor_key])
                    if target_zone_key is not None:
                        frame_values += flatten_numbers(payload[target_zone_key])
                    if imu_key is not None:
                        frame_values += flatten_numbers(payload[imu_key])
                    if pressure_key is not None:
                        frame_values += flatten_numbers(payload[pressure_key])
                return frame_values

        sensor_key = next((key for key in ("sensors", "distances", "distance") if key in payload), None)
        if sensor_key is not None and duty_key is not None and target_sensor_key is not None and target_zone_key is not None and imu_key is not None:
            values = (
                flatten_numbers(payload[sensor_key])
                + flatten_numbers(payload[duty_key])
                + flatten_numbers(payload[target_sensor_key])
                + flatten_numbers(payload[target_zone_key])
                + flatten_numbers(payload[imu_key])
            )
            if pressure_key is not None:
                values += flatten_numbers(payload[pressure_key])
            return values

    return flatten_numbers(payload)


def flatten_numbers(value):
    if isinstance(value, (int, float)):
        return [float(value)]
    if isinstance(value, list):
        result = []
        for item in value:
            result.extend(flatten_numbers(item))
        return result
    raise ValueError("JSON frame must contain numbers or nested numeric lists")


def clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def mix_rgb(start, end, ratio):
    ratio = clamp(ratio, 0.0, 1.0)
    return tuple(int(start[i] + (end[i] - start[i]) * ratio) for i in range(3))


def rgb_hex(rgb):
    return f"#{rgb[0]:02x}{rgb[1]:02x}{rgb[2]:02x}"


def format_cm(value):
    return f"{value:.0f}" if abs(value - round(value)) < 0.05 else f"{value:.1f}"


def range_ticks(maximum):
    maximum = max(VL53L5CX_MIN_RANGE_CM + 1.0, maximum)
    return [VL53L5CX_MIN_RANGE_CM + (maximum - VL53L5CX_MIN_RANGE_CM) * step / 4.0 for step in range(5)]


def panels_max_value(panels):
    values = [
        value
        for panel in panels
        for row in panel
        for value in row
        if value > VL53L5CX_MIN_RANGE_CM
    ]
    return max(values) if values else VL53L5CX_MIN_RANGE_CM + 1.0


def distance_ratio_cm(value, maximum=VL53L5CX_MAX_RANGE_CM):
    return clamp(
        (value - VL53L5CX_MIN_RANGE_CM) / max(1.0, maximum - VL53L5CX_MIN_RANGE_CM),
        0.0,
        1.0,
    )


def zone_center_angle(index, count, fov_degrees):
    return ((index + 0.5) / count - 0.5) * fov_degrees


def distance_color(value, age_ratio, maximum=VL53L5CX_MAX_RANGE_CM):
    close_red = (244, 63, 94)
    far_blue = (56, 189, 248)
    color = mix_rgb(close_red, far_blue, distance_ratio_cm(value, maximum))
    return rgb_hex(mix_rgb(color, (255, 255, 255), clamp(age_ratio * 0.70, 0.0, 0.70)))


def panel_distance_cm(panel):
    values = [value for row in panel for value in row if value > 0]
    return min(values) if values else 0.0


def duty_color(value):
    ratio = clamp((value - DUTY_MINIMUM) / (DUTY_MAXIMUM - DUTY_MINIMUM), 0.0, 1.0)
    return rgb_hex(mix_rgb((37, 99, 235), (239, 68, 68), ratio))


def imu_scaled_values(imu_values):
    if len(imu_values) < IMU_VALUES_PER_FRAME:
        return {
            "ok": False,
            "ax_g": 0.0,
            "ay_g": 0.0,
            "az_g": 0.0,
            "gx_dps": 0.0,
            "gy_dps": 0.0,
            "gz_dps": 0.0,
            "temp_c": 0.0,
        }

    return {
        "ok": bool(round(imu_values[0])),
        "ax_g": imu_values[1] / ACCEL_COUNTS_PER_G,
        "ay_g": imu_values[2] / ACCEL_COUNTS_PER_G,
        "az_g": imu_values[3] / ACCEL_COUNTS_PER_G,
        "gx_dps": imu_values[4] / GYRO_COUNTS_PER_DPS,
        "gy_dps": imu_values[5] / GYRO_COUNTS_PER_DPS,
        "gz_dps": imu_values[6] / GYRO_COUNTS_PER_DPS,
        "temp_c": imu_values[7] / 340.0 + 36.53,
    }


def estimate_pitch_roll_degrees(imu):
    ax = imu["ax_g"]
    ay = imu["ay_g"]
    az = imu["az_g"]
    pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
    roll = math.degrees(math.atan2(ay, az if abs(az) > 1e-6 else 1e-6))
    return pitch, roll


def pressure_summary(pressure_values):
    if len(pressure_values) >= 14:
        force_raw, force_mv, force_pressed = pressure_values[:3]
        encoder, button, motor_enabled, strength, mode, imu_status, imu_id = pressure_values[7:14]
        mode_names = {0: "quick", 1: "fast", 2: "adaptive", 3: "slow", 4: "very slow", 5: "off"}
        imu_names = {0: "OK", 1: "I2C", 2: "ID"}
        return (
            f"Force {force_raw:.0f}/{force_mv:.0f}mV P{force_pressed:.0f}   "
            f"Enc {encoder:.0f} {'P' if round(button) else 'R'}   "
            f"Motors {'on' if round(motor_enabled) else 'off'} {strength:.0f}%   "
            f"Mode {mode:.0f} {mode_names.get(int(mode), '')}   "
            f"IMU {imu_names.get(int(imu_status), str(int(imu_status)))} 0x{int(imu_id):02X}"
        )

    values = (list(pressure_values) + [0.0] * PRESSURE_VALUES_PER_FRAME)[:PRESSURE_VALUES_PER_FRAME]
    pc2_raw, pc2_mv, pc2_pressed, pc3_raw, pc3_mv, pc3_pressed, stream_enabled = values
    return (
        f"PC2 {pc2_raw:.0f}/{pc2_mv:.0f}mV P{pc2_pressed:.0f}   "
        f"PC3 {pc3_raw:.0f}/{pc3_mv:.0f}mV P{pc3_pressed:.0f}   "
        f"Stream {stream_enabled:.0f}"
    )


def demo_target_values(panels):
    target_sensor_values = []
    target_zone_values = []
    for motor in range(MOTOR_COUNT):
        mapped_sensors = MOTOR_SENSOR_MAP[motor]
        best_zone = 0
        best_distance = None
        best_sensor = mapped_sensors[0]
        for sensor_index in mapped_sensors:
            panel = panels[sensor_index]
            for row in range(ROWS):
                for col in range(COLS):
                    value = panel[row][col]
                    if best_distance is None or value < best_distance:
                        best_distance = value
                        best_sensor = sensor_index
                        best_zone = row * COLS + col + 1
        target_sensor_values.append(float(best_sensor + 1))
        target_zone_values.append(float(best_zone))
    return target_sensor_values, target_zone_values


def normalize(vector):
    length = math.sqrt(sum(component * component for component in vector))
    if length <= 1e-9:
        return (0.0, 0.0, 0.0)
    return tuple(component / length for component in vector)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def mul(a, scalar):
    return (a[0] * scalar, a[1] * scalar, a[2] * scalar)


def rotate_z(point, degrees):
    angle = math.radians(degrees)
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    x, y, z = point
    return (x * cos_a - y * sin_a, x * sin_a + y * cos_a, z)


class Hat3DCanvas(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg=BACKGROUND, highlightthickness=0)
        self.frames = []
        self.duty_values = [0.0] * MOTOR_COUNT
        self.target_sensor_values = [0.0] * MOTOR_COUNT
        self.imu_values = [0.0] * IMU_VALUES_PER_FRAME
        self.pressure_values = [0.0] * PRESSURE_VALUES_PER_FRAME
        self.heading_degrees = 0.0
        self.last_imu_time = None
        self.pressure_detected = False
        self.trail_seconds = DEFAULT_TRAIL_SECONDS
        self.camera_yaw = 42.0
        self.camera_pitch = 28.0
        self.camera_distance = 13.0
        self.range_max_cm = VL53L5CX_MIN_RANGE_CM + 1.0
        self.drag_start = None
        self.bind("<Configure>", lambda _event: self.redraw())
        self.bind("<ButtonPress-1>", self.begin_drag)
        self.bind("<B1-Motion>", self.drag_camera)
        self.bind("<MouseWheel>", self.zoom_camera)
        self.bind("<Button-4>", lambda _event: self.zoom_by(0.90))
        self.bind("<Button-5>", lambda _event: self.zoom_by(1.10))
        self.after(RENDER_MS, self.render_loop)

    def set_trail_seconds(self, seconds):
        self.trail_seconds = max(2.0, seconds)
        self.prune_frames(time.time())
        self.redraw()

    def clear_history(self):
        self.frames = []
        self.range_max_cm = VL53L5CX_MIN_RANGE_CM + 1.0
        self.redraw()

    def reset_camera(self):
        self.camera_yaw = 42.0
        self.camera_pitch = 28.0
        self.camera_distance = 13.0
        self.redraw()

    def reset_orientation(self):
        self.heading_degrees = 0.0
        self.last_imu_time = None
        self.redraw()

    def set_pressure_detected(self, detected):
        self.pressure_detected = detected
        self.redraw()

    def add_frame(self, panels, duty_values, target_sensor_values, imu_values, pressure_values, now):
        self.frames.append((now, panels))
        self.duty_values = list(duty_values)
        self.target_sensor_values = list(target_sensor_values)
        self.pressure_values = list(pressure_values)
        self.update_imu_orientation(imu_values, now)
        self.prune_frames(now)
        self.redraw()

    def update_imu_orientation(self, imu_values, now):
        self.imu_values = list(imu_values)
        imu = imu_scaled_values(imu_values)
        if not imu["ok"]:
            self.last_imu_time = None
            return

        if self.last_imu_time is not None:
            dt = max(0.0, min(0.25, now - self.last_imu_time))
            gz_dps = imu["gz_dps"] if abs(imu["gz_dps"]) >= GYRO_Z_DEADBAND_DPS else 0.0
            self.heading_degrees = (self.heading_degrees + gz_dps * dt) % 360.0
        self.last_imu_time = now

    def prune_frames(self, now):
        oldest = now - self.trail_seconds
        self.frames = [(stamp, panels) for stamp, panels in self.frames if stamp >= oldest]
        if len(self.frames) > MAX_STORED_FRAMES:
            self.frames = self.frames[-MAX_STORED_FRAMES:]
        self.range_max_cm = max(
            [panels_max_value(panels) for _stamp, panels in self.frames],
            default=VL53L5CX_MIN_RANGE_CM + 1.0,
        )

    def render_loop(self):
        self.prune_frames(time.time())
        self.redraw()
        self.after(RENDER_MS, self.render_loop)

    def begin_drag(self, event):
        self.drag_start = (event.x, event.y, self.camera_yaw, self.camera_pitch)

    def drag_camera(self, event):
        if self.drag_start is None:
            return
        start_x, start_y, start_yaw, start_pitch = self.drag_start
        self.camera_yaw = start_yaw + (event.x - start_x) * 0.35
        self.camera_pitch = clamp(start_pitch - (event.y - start_y) * 0.25, -10.0, 80.0)
        self.redraw()

    def zoom_camera(self, event):
        self.zoom_by(0.90 if event.delta > 0 else 1.10)

    def zoom_by(self, scale):
        self.camera_distance = clamp(self.camera_distance * scale, 6.0, 28.0)
        self.redraw()

    def camera_basis(self):
        yaw = math.radians(self.camera_yaw)
        pitch = math.radians(self.camera_pitch)
        distance = self.camera_distance
        camera = (
            distance * math.cos(pitch) * math.sin(yaw),
            -distance * math.cos(pitch) * math.cos(yaw),
            distance * math.sin(pitch) + 2.6,
        )
        target = (0.0, 0.0, 1.0)
        forward = normalize(sub(target, camera))
        right = normalize(cross(forward, (0.0, 0.0, 1.0)))
        up = normalize(cross(right, forward))
        return camera, forward, right, up

    def project(self, point, basis, width, height):
        camera, forward, right, up = basis
        vector = sub(point, camera)
        x = dot(vector, right)
        y = dot(vector, up)
        z = dot(vector, forward)
        if z <= 0.05:
            return None
        focal = min(width, height) * 0.92
        return (width * 0.5 + focal * x / z, height * 0.52 - focal * y / z, z)

    def redraw(self):
        self.delete("all")
        width = max(1, self.winfo_width())
        height = max(1, self.winfo_height())
        basis = self.camera_basis()
        draw_items = []

        self.draw_background(width, height)
        self.add_grid_items(draw_items, basis, width, height)
        self.add_tof_dot_items(draw_items, basis, width, height)
        self.add_hat_items(draw_items, basis, width, height)
        self.add_motor_items(draw_items, basis, width, height)

        for depth, item_type, payload in sorted(draw_items, key=lambda item: item[0], reverse=True):
            if item_type == "line":
                self.create_line(*payload["coords"], fill=payload["fill"], width=payload.get("width", 1))
            elif item_type == "poly":
                self.create_polygon(payload["coords"], fill=payload["fill"], outline=payload.get("outline", ""), width=payload.get("width", 1), smooth=payload.get("smooth", False))
            elif item_type == "oval":
                x, y, radius = payload["x"], payload["y"], payload["radius"]
                self.create_oval(
                    x - radius,
                    y - radius,
                    x + radius,
                    y + radius,
                    fill=payload["fill"],
                    outline=payload.get("outline", ""),
                    width=payload.get("width", 1),
                )
            elif item_type == "text":
                self.create_text(payload["x"], payload["y"], text=payload["text"], fill=payload["fill"], font=payload["font"], anchor=payload.get("anchor", "center"))

        self.draw_overlay(width, height)

    def draw_background(self, width, height):
        for x in range(0, width, 24):
            color = GRID if x % 120 == 0 else GRID_LIGHT
            self.create_line(x, 0, x, height, fill=color)
        for y in range(0, height, 24):
            color = GRID if y % 120 == 0 else GRID_LIGHT
            self.create_line(0, y, width, y, fill=color)

    def add_line_item(self, items, p1, p2, basis, width, height, fill=GRID, line_width=1):
        projected_1 = self.project(p1, basis, width, height)
        projected_2 = self.project(p2, basis, width, height)
        if projected_1 is None or projected_2 is None:
            return
        depth = (projected_1[2] + projected_2[2]) / 2.0
        items.append((depth, "line", {"coords": (projected_1[0], projected_1[1], projected_2[0], projected_2[1]), "fill": fill, "width": line_width}))

    def add_grid_items(self, items, basis, width, height):
        grid_extent = 6.2
        step = 1.0
        value = -grid_extent
        while value <= grid_extent + 1e-6:
            fill = GRID if abs(value) < 1e-6 else "#e5e7eb"
            self.add_line_item(items, (-grid_extent, value, 0.0), (grid_extent, value, 0.0), basis, width, height, fill=fill)
            self.add_line_item(items, (value, -grid_extent, 0.0), (value, grid_extent, 0.0), basis, width, height, fill=fill)
            value += step

        for index, cm in enumerate(range_ticks(self.range_max_cm)):
            radius = 1.8 + distance_ratio_cm(cm, self.range_max_cm) * 4.8
            points = []
            for index in range(96):
                angle = 2.0 * math.pi * index / 96
                projected = self.project((math.cos(angle) * radius, math.sin(angle) * radius, 0.02), basis, width, height)
                if projected:
                    points.extend((projected[0], projected[1]))
            if len(points) >= 4:
                items.append((basis[0][2], "line", {"coords": points, "fill": "#cbd5e1", "width": 2 if index in (0, 4) else 1}))

            projected_label = self.project((radius, 0.0, 0.04), basis, width, height)
            if projected_label:
                items.append((projected_label[2] - 0.01, "text", {"x": projected_label[0] + 8, "y": projected_label[1], "text": f"{format_cm(cm)} cm", "fill": INK, "font": ("Segoe UI", 8, "bold"), "anchor": "w"}))

    def add_tof_dot_items(self, items, basis, width, height):
        now = time.time()
        for stamp, panels in self.frames:
            age_ratio = clamp((now - stamp) / self.trail_seconds, 0.0, 1.0)
            for sensor_index, panel in enumerate(panels):
                value = panel_distance_cm(panel)
                if value <= 0:
                    continue

                base_angle = math.radians(SENSOR_ANGLES_DEGREES[sensor_index] + self.heading_degrees)
                distance_ratio = distance_ratio_cm(value, self.range_max_cm)
                radial = 1.8 + distance_ratio * 4.8
                color = distance_color(value, age_ratio, self.range_max_cm)
                line_width = max(2, int(5 - age_ratio * 3))

                origin = (math.cos(base_angle) * 1.95, math.sin(base_angle) * 1.95, 0.70)
                projected_origin = self.project(origin, basis, width, height)
                if projected_origin:
                    items.append((projected_origin[2], "oval", {"x": projected_origin[0], "y": projected_origin[1], "radius": 5.5, "fill": color, "outline": "#ffffff"}))

                for wave in range(1, 4):
                    wave_radius = 1.95 + (radial - 1.95) * wave / 3.0
                    spread = math.radians(12 + wave * 5)
                    projected_points = []
                    depths = []
                    for step in range(19):
                        angle = base_angle - spread + (2.0 * spread * step / 18.0)
                        point = (
                            math.cos(angle) * wave_radius,
                            math.sin(angle) * wave_radius,
                            0.72 + 0.10 * wave,
                        )
                        projected = self.project(point, basis, width, height)
                        if projected:
                            projected_points.extend((projected[0], projected[1]))
                            depths.append(projected[2])
                    if len(projected_points) >= 4 and depths:
                        items.append((sum(depths) / len(depths), "line", {"coords": projected_points, "fill": color, "width": line_width}))

        for sensor_index, degrees in enumerate(SENSOR_ANGLES_DEGREES):
            angle = math.radians(degrees + self.heading_degrees)
            projected = self.project((math.cos(angle) * 7.35, math.sin(angle) * 7.35, 0.28), basis, width, height)
            if projected:
                items.append((
                    projected[2] - 0.01,
                    "oval",
                    {
                        "x": projected[0],
                        "y": projected[1],
                        "radius": 15,
                        "fill": SENSOR_COLORS[sensor_index],
                        "outline": "#ffffff",
                        "width": 2,
                    },
                ))
                items.append((
                    projected[2] - 0.02,
                    "text",
                    {
                        "x": projected[0],
                        "y": projected[1] + 29,
                        "text": SENSOR_DIRECTIONS[sensor_index],
                        "fill": INK,
                        "font": ("Segoe UI", 9, "bold"),
                    },
                ))

    def add_hat_items(self, items, basis, width, height):
        heading = self.heading_degrees
        brim = self.ellipse_3d(2.25, 1.25, 0.52, heading, 96)
        brim_inner = self.ellipse_3d(1.65, 0.88, 0.55, heading, 96)
        crown_bottom = self.ellipse_3d(1.05, 0.74, 0.65, heading, 64)
        crown_top = self.ellipse_3d(0.88, 0.62, 1.65, heading, 64)

        self.add_projected_polygon(items, brim, basis, width, height, HAT_DARK, "")
        self.add_projected_polygon(items, brim_inner, basis, width, height, HAT_BLACK, "")
        self.add_cylinder_side(items, crown_bottom, crown_top, basis, width, height, HAT_BLACK)
        self.add_projected_polygon(items, crown_top, basis, width, height, HAT_MID, "")

        front = rotate_z((0.0, -1.70, 0.68), heading)
        left = rotate_z((-0.35, -0.82, 0.70), heading)
        right = rotate_z((0.35, -0.82, 0.70), heading)
        self.add_projected_polygon(items, [front, left, right], basis, width, height, "#27272a", HAT_HIGHLIGHT)

    def ellipse_3d(self, radius_x, radius_y, z, heading_degrees, count):
        points = []
        for index in range(count):
            theta = 2.0 * math.pi * index / count
            points.append(rotate_z((math.cos(theta) * radius_x, math.sin(theta) * radius_y, z), heading_degrees))
        return points

    def add_cylinder_side(self, items, bottom, top, basis, width, height, fill):
        count = min(len(bottom), len(top))
        step = max(1, count // 16)
        for index in range(0, count, step):
            next_index = (index + step) % count
            polygon = [bottom[index], bottom[next_index], top[next_index], top[index]]
            shade = fill if index % (step * 2) == 0 else HAT_MID
            self.add_projected_polygon(items, polygon, basis, width, height, shade, "")

    def add_projected_polygon(self, items, points, basis, width, height, fill, outline):
        projected = [self.project(point, basis, width, height) for point in points]
        if any(point is None for point in projected):
            return
        coords = []
        for point in projected:
            coords.extend((point[0], point[1]))
        depth = sum(point[2] for point in projected) / len(projected)
        items.append((depth, "poly", {"coords": coords, "fill": fill, "outline": outline, "width": 1, "smooth": True}))

    def add_motor_items(self, items, basis, width, height):
        for motor, duty in enumerate(self.duty_values):
            angle = math.radians(MOTOR_ANGLES_DEGREES[motor] + self.heading_degrees)
            point = (math.cos(angle) * 1.38, math.sin(angle) * 1.38, 0.90)
            projected = self.project(point, basis, width, height)
            if not projected:
                continue
            items.append((projected[2], "oval", {"x": projected[0], "y": projected[1], "radius": 14, "fill": duty_color(duty), "outline": "#111827"}))
            items.append((projected[2] - 0.01, "text", {"x": projected[0], "y": projected[1], "text": f"M{motor + 1}\nS{self.target_sensor_values[motor]:.0f}", "fill": "#ffffff", "font": ("Segoe UI", 7, "bold")}))

    def draw_overlay(self, width, height):
        imu = imu_scaled_values(self.imu_values)
        pitch, roll = estimate_pitch_roll_degrees(imu)
        status = "Pressure detected" if self.pressure_detected else "Pressure not detected"
        self.create_text(width * 0.5, 34, text=status, fill="#16a34a" if self.pressure_detected else "#dc2626", font=("Segoe UI", 14, "bold"))
        self.create_text(width * 0.5, 58, text=pressure_summary(self.pressure_values), fill=INK, font=("Segoe UI", 9, "bold"))
        self.create_text(24, 26, anchor="w", text="Drag to orbit camera   Wheel to zoom", fill=INK, font=("Segoe UI", 10, "bold"))
        self.create_text(24, height - 48, anchor="w", text=f"Trail {self.trail_seconds:.0f}s   Range 0-{format_cm(self.range_max_cm)} cm   FOV 45x45 deg", fill=INK, font=("Segoe UI", 9))
        self.create_text(
            width - 24,
            24,
            anchor="ne",
            text=f"GY-521 / MPU-6050: {'OK' if imu['ok'] else 'missing'}",
            fill="#16a34a" if imu["ok"] else "#dc2626",
            font=("Segoe UI", 10, "bold"),
        )
        self.create_text(
            width - 24,
            48,
            anchor="ne",
            text=f"Orientation {self.heading_degrees:05.1f} deg   Pitch {pitch:.1f}   Roll {roll:.1f}",
            fill=INK,
            font=("Segoe UI", 9),
        )
        self.create_text(
            width - 24,
            68,
            anchor="ne",
            text=f"Accel g X {imu['ax_g']:.2f} Y {imu['ay_g']:.2f} Z {imu['az_g']:.2f}   Temp {imu['temp_c']:.1f} C",
            fill=INK,
            font=("Segoe UI", 9),
        )


class Hat3DGui(tk.Tk):
    def __init__(self, port, baudrate, demo, trail_minutes, sample_seconds, stream_port=None, auto_start=False, geometry=None):
        super().__init__()
        self.title("STM32 3D Hat Distance Monitor")
        self.geometry(geometry or "1200x780")
        self.minsize(980, 660)
        self.configure(bg=BACKGROUND)

        self.port = tk.StringVar(value=port or self.default_port())
        self.baudrate = tk.IntVar(value=baudrate)
        self.stream_port = stream_port
        self.demo_mode = tk.BooleanVar(value=demo)
        self.trail_seconds_var = tk.DoubleVar(value=trail_minutes * 60.0)
        self.sample_seconds = max(0.1, sample_seconds)
        self.frame_number = 0
        self.running = False
        self.reader = None
        self.stop_event = threading.Event()
        self.input_queue = queue.Queue()
        self.last_frame_time = None
        self.last_saved_frame_time = 0.0
        self.pressure_detected = False

        self.build_layout()
        self.canvas.set_trail_seconds(self.trail_seconds_var.get())
        self.after(QUEUE_POLL_MS, self.process_queue)
        if auto_start:
            self.after(300, self.start)

    def default_port(self):
        if serial is None:
            return "COM13"
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            return "COM13"
        port_names = [port.device for port in ports]
        if "COM13" in port_names:
            return "COM13"
        return max(port_names, key=com_sort_key)

    def build_layout(self):
        controls = tk.Frame(self, bg=BACKGROUND)
        controls.pack(fill="x", padx=28, pady=(16, 10))

        ttk.Label(controls, text="Port").pack(side="left")
        ttk.Entry(controls, textvariable=self.port, width=12).pack(side="left", padx=(6, 14))

        ttk.Label(controls, text="Baud").pack(side="left")
        ttk.Entry(controls, textvariable=self.baudrate, width=10).pack(side="left", padx=(6, 14))

        ttk.Label(controls, text="Trail sec").pack(side="left")
        trail = ttk.Spinbox(
            controls,
            from_=2.0,
            to=120.0,
            increment=1.0,
            textvariable=self.trail_seconds_var,
            width=6,
            command=self.update_trail_length,
        )
        trail.pack(side="left", padx=(6, 14))
        trail.bind("<Return>", lambda _event: self.update_trail_length())
        trail.bind("<FocusOut>", lambda _event: self.update_trail_length())

        ttk.Checkbutton(controls, text="Demo data", variable=self.demo_mode).pack(side="left", padx=(0, 16))

        self.start_button = tk.Button(
            controls,
            text="start",
            command=self.start,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 11, "bold"),
            width=9,
            relief="solid",
            borderwidth=1,
        )
        self.start_button.pack(side="left", padx=(0, 8))

        self.stop_button = tk.Button(
            controls,
            text="stop",
            command=self.stop,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 11, "bold"),
            width=9,
            relief="solid",
            borderwidth=1,
            state="disabled",
        )
        self.stop_button.pack(side="left")

        self.zero_button = tk.Button(
            controls,
            text="zero orient",
            command=self.zero_orientation,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            width=12,
            relief="solid",
            borderwidth=1,
        )
        self.zero_button.pack(side="left", padx=(8, 0))

        self.camera_button = tk.Button(
            controls,
            text="reset camera",
            command=self.reset_camera,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            width=12,
            relief="solid",
            borderwidth=1,
        )
        self.camera_button.pack(side="left", padx=(8, 0))

        self.frame_label = tk.Label(
            controls,
            text="Frame: #0",
            bg=BACKGROUND,
            fg=INK,
            font=("Segoe UI", 12),
        )
        self.frame_label.pack(side="right", padx=(18, 0))

        self.canvas = Hat3DCanvas(self)
        self.canvas.pack(fill="both", expand=True, padx=18, pady=(0, 18))

    def update_trail_length(self):
        try:
            trail_seconds = parse_float_var(self.trail_seconds_var, "Trail sec", minimum=2.0, maximum=120.0)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            return
        self.canvas.set_trail_seconds(trail_seconds)

    def zero_orientation(self):
        self.canvas.reset_orientation()

    def reset_camera(self):
        self.canvas.reset_camera()

    def start(self):
        if self.running:
            return

        try:
            baudrate = parse_int_var(self.baudrate, "Baud", minimum=1)
            trail_seconds = parse_float_var(self.trail_seconds_var, "Trail sec", minimum=2.0, maximum=120.0)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            return

        self.running = True
        self.frame_number = 0
        self.last_frame_time = None
        self.last_saved_frame_time = 0.0
        self.pressure_detected = False
        self.stop_event.clear()
        self.canvas.clear_history()
        self.canvas.set_trail_seconds(trail_seconds)
        self.set_pressure_status(False)
        self.start_button.configure(state="disabled")
        self.stop_button.configure(state="normal")

        if self.demo_mode.get():
            self.set_pressure_status(True)
            self.after(DEMO_FRAME_MS, self.emit_demo_frame)
            return

        if self.stream_port:
            self.reader = SocketLineReader("127.0.0.1", self.stream_port, self.input_queue, self.stop_event)
        else:
            self.reader = SerialReader(self.port.get().strip(), baudrate, self.input_queue, self.stop_event)
        self.reader.start()

    def stop(self):
        self.running = False
        self.stop_event.set()
        self.last_frame_time = None
        self.pressure_detected = False
        if self.reader:
            self.reader.close()
            self.reader = None
        self.start_button.configure(state="normal")
        self.stop_button.configure(state="disabled")
        self.set_pressure_status(False)

    def set_pressure_status(self, detected):
        self.pressure_detected = detected
        self.canvas.set_pressure_detected(detected)

    def emit_demo_frame(self):
        if not self.running or not self.demo_mode.get():
            return

        panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values = parse_sensor_line(demo_stm32_frame())
        self.update_frame(panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values)
        self.after(DEMO_FRAME_MS, self.emit_demo_frame)

    def process_queue(self):
        processed = 0
        while processed < MAX_QUEUE_MESSAGES_PER_TICK:
            try:
                message_type, payload = self.input_queue.get_nowait()
            except queue.Empty:
                break
            processed += 1

            if message_type == "line":
                try:
                    panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values = parse_sensor_line(payload)
                except ValueError:
                    continue
                self.last_frame_time = time.time()
                self.set_pressure_status(True)
                self.update_frame(panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values)
            elif message_type == "error":
                messagebox.showerror("Serial error", payload)
                self.stop()

        self.update_pressure_status_from_timeout()
        self.after(QUEUE_POLL_MS, self.process_queue)

    def update_pressure_status_from_timeout(self):
        if not self.running or self.demo_mode.get() or not self.pressure_detected:
            return
        if self.last_frame_time is None:
            return
        if time.time() - self.last_frame_time >= PRESSURE_LOST_TIMEOUT_SECONDS:
            self.set_pressure_status(False)

    def update_frame(self, panels, duty_values, target_sensor_values, _target_zone_values, imu_values, pressure_values):
        now = time.time()
        self.frame_number += 1
        self.frame_label.configure(text=f"Frame: #{self.frame_number}")

        if now - self.last_saved_frame_time < self.sample_seconds:
            self.canvas.duty_values = list(duty_values)
            self.canvas.target_sensor_values = list(target_sensor_values)
            self.canvas.pressure_values = list(pressure_values)
            self.canvas.update_imu_orientation(imu_values, now)
            self.canvas.redraw()
            return

        self.last_saved_frame_time = now
        self.canvas.add_frame(panels, duty_values, target_sensor_values, imu_values, pressure_values, now)


def main():
    parser = argparse.ArgumentParser(description="STM32 3D hat distance GUI")
    parser.add_argument("--port", default=None, help="Serial port, for example COM13. Defaults to COM13 when available.")
    parser.add_argument("--baud", type=int, default=STM32_BAUD, help="Serial baud rate")
    parser.add_argument("--demo", action="store_true", help="Run without hardware using generated data")
    parser.add_argument("--trail-minutes", type=float, default=DEFAULT_TRAIL_SECONDS / 60.0, help="Minutes that distance dots stay visible")
    parser.add_argument("--sample-seconds", type=float, default=DEFAULT_SAMPLE_SECONDS, help="Seconds between saved dot frames")
    parser.add_argument("--stream-port", type=int, help="Local shared stream port from the app switcher")
    parser.add_argument("--auto-start", action="store_true", help="Start immediately after opening")
    parser.add_argument("--geometry", help="Tk window geometry, for example 960x540+0+0")
    args = parser.parse_args()

    app = Hat3DGui(args.port, args.baud, args.demo, args.trail_minutes, args.sample_seconds, args.stream_port, args.auto_start, args.geometry)
    app.mainloop()


if __name__ == "__main__":
    main()
