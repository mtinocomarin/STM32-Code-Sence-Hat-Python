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
PRESSURE_LOST_TIMEOUT_SECONDS = 1.0
DEFAULT_TRAIL_SECONDS = 5.0
DEFAULT_SAMPLE_SECONDS = 0.2
QUEUE_POLL_MS = 20
HISTORY_REFRESH_MS = 250
DEMO_FRAME_MS = 100
MIN_REDRAW_SECONDS = 1.0 / 20.0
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
VL53L5CX_MIN_RANGE_CM = 0.0
VL53L5CX_MAX_RANGE_CM = 300.0
VL53L5CX_SIDE_FOV_DEGREES = 45.0
VL53L5CX_DIAGONAL_FOV_DEGREES = 65.0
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
        duty_key = next(
            (
                key
                for key in (
                    "duties",
                    "duty",
                    "motor_duties",
                    "motorDuties",
                    "motor_duty",
                    "motorDuty",
                    "pwm",
                    "pwms",
                    "motors",
                    "motor_pwm",
                    "motorPwm",
                )
                if key in payload
            ),
            None,
        )
        target_sensor_key = next(
            (
                key
                for key in (
                    "target_sensors",
                    "targetSensors",
                    "target_sensor",
                    "targetSensor",
                    "sensor_targets",
                    "sensorTargets",
                    "targets",
                )
                if key in payload
            ),
            None,
        )
        target_zone_key = next(
            (
                key
                for key in (
                    "target_zones",
                    "targetZones",
                    "target_zone",
                    "targetZone",
                    "zones",
                    "zone",
                )
                if key in payload
            ),
            None,
        )
        imu_key = next(
            (
                key
                for key in (
                    "imu",
                    "imu_values",
                    "imuValues",
                    "mpu",
                    "mpu6050",
                    "mpu_6050",
                    "gy521",
                    "gy_521",
                )
                if key in payload
            ),
            None,
        )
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


def zone_center_angle(index, count, fov_degrees):
    return ((index + 0.5) / count - 0.5) * fov_degrees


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


def distance_color(value, age_ratio, maximum=VL53L5CX_MAX_RANGE_CM):
    distance_ratio = distance_ratio_cm(value, maximum)
    close_red = (244, 63, 94)
    far_blue = (56, 189, 248)
    color = mix_rgb(close_red, far_blue, distance_ratio)
    fade_target = (255, 255, 255)
    return rgb_hex(mix_rgb(color, fade_target, clamp(age_ratio * 0.72, 0.0, 0.72)))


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


class LocationCanvas(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg=BACKGROUND, highlightthickness=0)
        self.frames = []
        self.duty_values = [0.0] * MOTOR_COUNT
        self.target_sensor_values = [0.0] * MOTOR_COUNT
        self.imu_values = [0.0] * IMU_VALUES_PER_FRAME
        self.pressure_values = [0.0] * PRESSURE_VALUES_PER_FRAME
        self.heading_degrees = 0.0
        self.last_imu_time = None
        self.last_draw_time = 0.0
        self.pending_redraw = False
        self.trail_seconds = DEFAULT_TRAIL_SECONDS
        self.pressure_detected = False
        self.range_max_cm = VL53L5CX_MIN_RANGE_CM + 1.0
        self.bind("<Configure>", lambda _event: self.request_redraw(force=True))
        self.after(HISTORY_REFRESH_MS, self.refresh_history)

    def set_trail_seconds(self, seconds):
        self.trail_seconds = max(5.0, seconds)
        self.prune_frames(time.time())
        self.request_redraw(force=True)

    def clear_history(self):
        self.frames = []
        self.range_max_cm = VL53L5CX_MIN_RANGE_CM + 1.0
        self.request_redraw(force=True)

    def reset_heading(self):
        self.heading_degrees = 0.0
        self.last_imu_time = None
        self.request_redraw(force=True)

    def set_pressure_detected(self, detected):
        self.pressure_detected = detected
        self.request_redraw()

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

    def add_frame(self, panels, duty_values, target_sensor_values, imu_values, pressure_values, now):
        self.frames.append((now, panels))
        self.duty_values = list(duty_values)
        self.target_sensor_values = list(target_sensor_values)
        self.pressure_values = list(pressure_values)
        self.update_imu_orientation(imu_values, now)
        self.prune_frames(now)
        self.request_redraw()

    def prune_frames(self, now):
        oldest = now - self.trail_seconds
        self.frames = [(stamp, panels) for stamp, panels in self.frames if stamp >= oldest]
        if len(self.frames) > MAX_STORED_FRAMES:
            self.frames = self.frames[-MAX_STORED_FRAMES:]
        self.range_max_cm = max(
            [panels_max_value(panels) for _stamp, panels in self.frames],
            default=VL53L5CX_MIN_RANGE_CM + 1.0,
        )

    def refresh_history(self):
        self.prune_frames(time.time())
        self.request_redraw()
        self.after(HISTORY_REFRESH_MS, self.refresh_history)

    def request_redraw(self, force=False):
        now = time.time()
        if force:
            self.pending_redraw = False
            self.last_draw_time = now
            self.redraw()
            return

        elapsed = now - self.last_draw_time
        if elapsed >= MIN_REDRAW_SECONDS:
            self.pending_redraw = False
            self.last_draw_time = now
            self.redraw()
            return

        if not self.pending_redraw:
            self.pending_redraw = True
            delay_ms = max(1, int((MIN_REDRAW_SECONDS - elapsed) * 1000))
            self.after(delay_ms, self.flush_redraw)

    def flush_redraw(self):
        self.pending_redraw = False
        self.last_draw_time = time.time()
        self.redraw()

    def redraw(self):
        self.delete("all")
        width = max(1, self.winfo_width())
        height = max(1, self.winfo_height())
        center_x = width * 0.50
        center_y = height * 0.53
        short_side = min(width, height)
        scene_radius = short_side * 0.46
        center_radius = short_side * 0.092
        motor_radius = short_side * 0.115
        inner_radius = max(motor_radius + 58.0, scene_radius * 0.34)
        outer_radius = max(inner_radius + 120.0, scene_radius)

        self.draw_background(width, height)
        self.draw_frame(width, height)
        self.draw_distance_grid(center_x, center_y, inner_radius, outer_radius)
        self.draw_points(center_x, center_y, inner_radius, outer_radius)
        self.draw_hat(center_x, center_y, center_radius)
        self.draw_motors(center_x, center_y, motor_radius)
        self.draw_imu_status(width)
        self.draw_legend(width, height)

    def draw_background(self, width, height):
        for x in range(0, width, 20):
            color = GRID if x % 100 == 0 else GRID_LIGHT
            self.create_line(x, 0, x, height, fill=color)
        for y in range(0, height, 20):
            color = GRID if y % 100 == 0 else GRID_LIGHT
            self.create_line(0, y, width, y, fill=color)

    def draw_frame(self, width, height):
        margin_x = max(54, int(width * 0.08))
        margin_y = max(54, int(height * 0.10))
        self.create_rectangle(
            margin_x,
            margin_y,
            width - margin_x,
            height - margin_y,
            outline=INK,
            width=1,
        )
        self.create_text(
            width * 0.50,
            margin_y + 38,
            text="Pressure detected" if self.pressure_detected else "Pressure not detected",
            fill="#16a34a" if self.pressure_detected else "#dc2626",
            font=("Segoe UI", 13, "bold"),
        )
        self.create_text(
            width * 0.50,
            margin_y + 62,
            text=pressure_summary(self.pressure_values),
            fill=INK,
            font=("Segoe UI", 9, "bold"),
        )

    def draw_distance_grid(self, center_x, center_y, inner_radius, outer_radius):
        for index, cm in enumerate(range_ticks(self.range_max_cm)):
            radius = inner_radius + distance_ratio_cm(cm, self.range_max_cm) * (outer_radius - inner_radius)
            self.create_oval(
                center_x - radius,
                center_y - radius,
                center_x + radius,
                center_y + radius,
                outline=GRID,
                width=2 if index in (0, 4) else 1,
            )
            self.create_text(
                center_x + radius + 8,
                center_y,
                anchor="w",
                text=f"{format_cm(cm)} cm",
                fill=INK,
                font=("Segoe UI", 9, "bold" if index in (0, 4) else "normal"),
            )

        self.create_text(
            center_x,
            center_y - inner_radius - 18,
            text="0 cm starts outside the motor ring",
            fill="#475569",
            font=("Segoe UI", 9),
        )

        for sensor_index in range(SENSOR_COUNT):
            angle = math.radians(SENSOR_ANGLES_DEGREES[sensor_index] + self.heading_degrees)
            label_radius = outer_radius + 24
            self.create_line(
                center_x + math.cos(angle) * inner_radius,
                center_y + math.sin(angle) * inner_radius,
                center_x + math.cos(angle) * outer_radius,
                center_y + math.sin(angle) * outer_radius,
                fill="#cbd5e1",
                width=1,
            )
            label_x = center_x + math.cos(angle) * label_radius
            label_y = center_y + math.sin(angle) * label_radius
            badge_radius = 13
            self.create_oval(
                label_x - badge_radius,
                label_y - badge_radius,
                label_x + badge_radius,
                label_y + badge_radius,
                fill=SENSOR_COLORS[sensor_index],
                outline="#ffffff",
                width=2,
            )
            self.create_text(
                label_x,
                label_y + 25,
                text=SENSOR_DIRECTIONS[sensor_index],
                fill=INK,
                font=("Segoe UI", 9, "bold"),
            )

    def draw_hat(self, center_x, center_y, radius):
        angle = math.radians(self.heading_degrees)
        brim_points = self.rotated_ellipse_points(center_x, center_y, radius * 3.15, radius * 1.72, angle, 72)
        crown_points = self.rotated_ellipse_points(center_x, center_y, radius * 1.45, radius * 1.02, angle, 72)
        band_points = self.rotated_ellipse_points(center_x, center_y, radius * 1.78, radius * 1.20, angle, 72)
        highlight_points = self.rotated_ellipse_points(
            center_x - math.sin(angle) * radius * 0.18,
            center_y + math.cos(angle) * radius * 0.18,
            radius * 2.58,
            radius * 1.34,
            angle,
            72,
        )

        self.create_polygon(brim_points, fill=HAT_DARK, outline="", smooth=True)
        self.create_polygon(highlight_points, outline=HAT_HIGHLIGHT, fill="", width=2, smooth=True)
        self.create_polygon(band_points, fill="#080808", outline="", smooth=True)
        self.create_polygon(crown_points, fill=HAT_BLACK, outline="", smooth=True)

        front_angle = angle - math.pi / 2
        tip_x = center_x + math.cos(front_angle) * radius * 1.62
        tip_y = center_y + math.sin(front_angle) * radius * 1.62
        left_x = center_x + math.cos(front_angle + 0.33) * radius * 1.03
        left_y = center_y + math.sin(front_angle + 0.33) * radius * 1.03
        right_x = center_x + math.cos(front_angle - 0.33) * radius * 1.03
        right_y = center_y + math.sin(front_angle - 0.33) * radius * 1.03
        self.create_polygon(
            tip_x,
            tip_y,
            left_x,
            left_y,
            right_x,
            right_y,
            fill="#27272a",
            outline=HAT_HIGHLIGHT,
            width=1,
        )
        self.create_text(
            center_x,
            center_y + radius * 2.10,
            text=f"HAT orientation {self.heading_degrees:05.1f} deg",
            fill=INK,
            font=("Segoe UI", 9, "bold"),
        )

    def rotated_ellipse_points(self, center_x, center_y, radius_x, radius_y, angle, count):
        points = []
        cos_a = math.cos(angle)
        sin_a = math.sin(angle)
        for index in range(count):
            theta = 2.0 * math.pi * index / count
            local_x = math.cos(theta) * radius_x
            local_y = math.sin(theta) * radius_y
            points.extend((
                center_x + local_x * cos_a - local_y * sin_a,
                center_y + local_x * sin_a + local_y * cos_a,
            ))
        return points

    def draw_motors(self, center_x, center_y, radius):
        for motor, duty in enumerate(self.duty_values):
            angle = math.radians(MOTOR_ANGLES_DEGREES[motor] + self.heading_degrees)
            box_x = center_x + math.cos(angle) * radius
            box_y = center_y + math.sin(angle) * radius
            half_w = 30
            half_h = 21
            self.create_rectangle(
                box_x - half_w,
                box_y - half_h,
                box_x + half_w,
                box_y + half_h,
                fill=duty_color(duty),
                outline="#e5e7eb",
                width=1,
            )
            self.create_text(
                box_x,
                box_y - 5,
                text=f"M{motor + 1}",
                fill="#ffffff",
                font=("Segoe UI", 9, "bold"),
            )
            self.create_text(
                box_x,
                box_y + 9,
                text=f"S{self.target_sensor_values[motor]:.0f}  PWM {duty:.0f}",
                fill="#ffffff",
                font=("Segoe UI", 7),
            )

    def draw_imu_status(self, width):
        imu = imu_scaled_values(self.imu_values)
        pitch, roll = estimate_pitch_roll_degrees(imu)
        status = "OK" if imu["ok"] else "missing"
        fill = "#16a34a" if imu["ok"] else "#dc2626"
        x = width - max(70, int(width * 0.09))
        y = 92
        self.create_text(
            x,
            y,
            anchor="ne",
            text=f"GY-521 / MPU-6050: {status}",
            fill=fill,
            font=("Segoe UI", 10, "bold"),
        )
        self.create_text(
            x,
            y + 22,
            anchor="ne",
            text=f"Accel g  X {imu['ax_g']:.2f}  Y {imu['ay_g']:.2f}  Z {imu['az_g']:.2f}",
            fill=INK,
            font=("Segoe UI", 9),
        )
        self.create_text(
            x,
            y + 42,
            anchor="ne",
            text=f"Gyro dps  X {imu['gx_dps']:.1f}  Y {imu['gy_dps']:.1f}  Z {imu['gz_dps']:.1f}    Temp {imu['temp_c']:.1f} C",
            fill=INK,
            font=("Segoe UI", 9),
        )
        self.create_text(
            x,
            y + 62,
            anchor="ne",
            text=f"Relative orientation {self.heading_degrees:05.1f} deg    Pitch {pitch:.1f} deg    Roll {roll:.1f} deg",
            fill=INK,
            font=("Segoe UI", 9),
        )

    def draw_points(self, center_x, center_y, inner_radius, outer_radius):
        now = time.time()
        if not self.frames:
            return

        for stamp, panels in self.frames:
            age = max(0.0, now - stamp)
            age_ratio = clamp(age / self.trail_seconds, 0.0, 1.0)
            for sensor_index, panel in enumerate(panels):
                value = panel_distance_cm(panel)
                if value <= 0:
                    continue
                base_degrees = SENSOR_ANGLES_DEGREES[sensor_index] + self.heading_degrees
                base_angle = math.radians(base_degrees)
                distance_ratio = distance_ratio_cm(value, self.range_max_cm)
                radial = inner_radius + distance_ratio * (outer_radius - inner_radius)
                color = distance_color(value, age_ratio, self.range_max_cm)
                width = max(2, int(6 - age_ratio * 4))

                origin_x = center_x + math.cos(base_angle) * inner_radius
                origin_y = center_y + math.sin(base_angle) * inner_radius
                self.create_oval(origin_x - 7, origin_y - 7, origin_x + 7, origin_y + 7, fill=color, outline="")

                for wave in range(1, 4):
                    wave_radius = inner_radius + (radial - inner_radius) * wave / 3.0
                    spread = math.radians(13 + wave * 5)
                    points = []
                    for step in range(17):
                        angle = base_angle - spread + (2.0 * spread * step / 16.0)
                        points.extend((
                            center_x + math.cos(angle) * wave_radius,
                            center_y + math.sin(angle) * wave_radius,
                        ))
                    self.create_line(points, fill=color, width=width, smooth=True, capstyle=tk.ROUND)

    def draw_legend(self, width, height):
        x = max(70, int(width * 0.09))
        y = height - max(66, int(height * 0.12))
        self.create_text(
            x,
            y,
            anchor="w",
            text="near",
            fill="#f43f5e",
            font=("Segoe UI", 10, "bold"),
        )
        self.create_text(
            x + 74,
            y,
            anchor="w",
            text="far",
            fill="#38bdf8",
            font=("Segoe UI", 10, "bold"),
        )
        self.create_text(
            x,
            y + 24,
            anchor="w",
            text=(
                f"trail {self.trail_seconds:.0f} sec  "
                f"range {VL53L5CX_MIN_RANGE_CM:.0f}-{format_cm(self.range_max_cm)} cm  "
                f"FOV {VL53L5CX_SIDE_FOV_DEGREES:.0f}x{VL53L5CX_SIDE_FOV_DEGREES:.0f} deg"
            ),
            fill=INK,
            font=("Segoe UI", 9),
        )


class LocationGui(tk.Tk):
    def __init__(self, port, baudrate, demo, trail_minutes, sample_seconds, stream_port=None, auto_start=False, geometry=None):
        super().__init__()
        self.title("STM32 Hat Orientation Location Monitor")
        self.geometry(geometry or "1180x760")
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
        self.location_canvas.set_trail_seconds(self.trail_seconds_var.get())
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
        controls.pack(fill="x", padx=28, pady=(18, 12))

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

        ttk.Checkbutton(controls, text="Demo data", variable=self.demo_mode).pack(side="left", padx=(0, 18))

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

        self.zero_heading_button = tk.Button(
            controls,
            text="zero orient",
            command=self.zero_heading,
            bg="#111827",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 10, "bold"),
            width=12,
            relief="solid",
            borderwidth=1,
        )
        self.zero_heading_button.pack(side="left", padx=(8, 0))

        self.frame_label = tk.Label(
            controls,
            text="Frame: #0",
            bg=BACKGROUND,
            fg=INK,
            font=("Segoe UI", 12),
        )
        self.frame_label.pack(side="right", padx=(18, 0))

        self.status_label = tk.Label(
            controls,
            text="Pressure not detected",
            bg=BACKGROUND,
            fg="#dc2626",
            font=("Segoe UI", 10, "bold"),
        )
        self.status_label.pack(side="right")

        self.location_canvas = LocationCanvas(self)
        self.location_canvas.pack(fill="both", expand=True, padx=18, pady=(0, 18))

    def update_trail_length(self):
        try:
            trail_seconds = parse_float_var(self.trail_seconds_var, "Trail sec", minimum=2.0, maximum=120.0)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            return
        self.location_canvas.set_trail_seconds(trail_seconds)

    def zero_heading(self):
        self.location_canvas.reset_heading()

    def start(self):
        if self.running:
            return

        try:
            baudrate = parse_int_var(self.baudrate, "Baud", minimum=1)
            trail_seconds = parse_float_var(self.trail_seconds_var, "Trail sec", minimum=2.0, maximum=120.0)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            self.status_label.configure(text=str(exc), fg="#dc2626")
            return

        self.running = True
        self.frame_number = 0
        self.last_frame_time = None
        self.last_saved_frame_time = 0.0
        self.pressure_detected = False
        self.stop_event.clear()
        self.location_canvas.clear_history()
        self.location_canvas.set_trail_seconds(trail_seconds)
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
        self.status_label.configure(
            text="Pressure detected" if detected else "Pressure not detected",
            fg="#16a34a" if detected else "#dc2626",
        )
        self.location_canvas.set_pressure_detected(detected)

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
                except ValueError as exc:
                    if str(exc) == "status line":
                        continue
                    self.status_label.configure(text=f"Bad frame: {exc}")
                    continue
                self.last_frame_time = time.time()
                self.set_pressure_status(True)
                self.update_frame(panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values)
            elif message_type == "status":
                if not self.pressure_detected:
                    self.set_pressure_status(False)
            elif message_type == "error":
                self.status_label.configure(text=payload)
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
            self.location_canvas.duty_values = list(duty_values)
            self.location_canvas.target_sensor_values = list(target_sensor_values)
            self.location_canvas.pressure_values = list(pressure_values)
            self.location_canvas.update_imu_orientation(imu_values, now)
            self.location_canvas.request_redraw()
            return

        self.last_saved_frame_time = now
        self.location_canvas.add_frame(panels, duty_values, target_sensor_values, imu_values, pressure_values, now)


def main():
    parser = argparse.ArgumentParser(description="STM32 hat orientation distance location GUI")
    parser.add_argument("--port", default=None, help="Serial port, for example COM13. Defaults to COM13 when available.")
    parser.add_argument("--baud", type=int, default=STM32_BAUD, help="Serial baud rate")
    parser.add_argument("--demo", action="store_true", help="Run without hardware using generated data")
    parser.add_argument("--trail-minutes", type=float, default=DEFAULT_TRAIL_SECONDS / 60.0, help="Minutes that distance dots stay visible")
    parser.add_argument("--sample-seconds", type=float, default=DEFAULT_SAMPLE_SECONDS, help="Seconds between saved dot frames")
    parser.add_argument("--stream-port", type=int, help="Local shared stream port from the app switcher")
    parser.add_argument("--auto-start", action="store_true", help="Start immediately after opening")
    parser.add_argument("--geometry", help="Tk window geometry, for example 960x540+0+0")
    args = parser.parse_args()

    app = LocationGui(args.port, args.baud, args.demo, args.trail_minutes, args.sample_seconds, args.stream_port, args.auto_start, args.geometry)
    app.mainloop()


if __name__ == "__main__":
    main()
