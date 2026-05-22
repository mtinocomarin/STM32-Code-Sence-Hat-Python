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

from gui_input_utils import parse_int_var
from stm32_ultra_adapter import (
    STM32_BAUD,
    STM32_COLS,
    STM32_DUTY_MAX,
    STM32_MOTOR_COUNT,
    STM32_ROWS,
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
VL53L5CX_MIN_RANGE_CM = 0.0
VL53L5CX_MAX_RANGE_CM = 300.0
ACCEL_COUNTS_PER_G = 8192.0
GYRO_COUNTS_PER_DPS = 65.5
PRESSURE_LOST_TIMEOUT_SECONDS = 1.0
MOTOR_SENSOR_MAP = (
    (0,),      # M1 -> S1
    (1,),      # M2 -> S2
    (2,),      # M3 -> S3
    (3,),      # M4 -> S4
    (4,),      # M5 -> S5
    (4, 5),    # M6 -> S5/S6
    (5,),      # M7 -> S6
    (5, 0),    # M8 -> S6/S1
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
            self.output_queue.put(("status", f"Connected to {self.port} at {self.baudrate} baud. Waiting for pressure sensor stream..."))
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
        pressure_key = next(
            (
                key
                for key in (
                    "pressure",
                    "pressures",
                    "pressure_values",
                    "pressureValues",
                    "pressure_sensors",
                    "pressureSensors",
                )
                if key in payload
            ),
            None,
        )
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


def panels_max_value(panels, fallback):
    values = [
        value
        for panel in panels
        for row in panel
        for value in row
        if value > VL53L5CX_MIN_RANGE_CM
    ]
    if not values:
        return fallback
    return max(fallback, max(values))


def color_for_value(value, minimum, maximum):
    if maximum <= minimum:
        ratio = 0.0
    else:
        ratio = max(0.0, min(1.0, (value - minimum) / (maximum - minimum)))

    low = (31, 41, 55)
    mid = (22, 163, 74)
    high = (239, 68, 68)

    if ratio < 0.5:
        t = ratio * 2.0
        rgb = tuple(int(low[i] + (mid[i] - low[i]) * t) for i in range(3))
    else:
        t = (ratio - 0.5) * 2.0
        rgb = tuple(int(mid[i] + (high[i] - mid[i]) * t) for i in range(3))

    return f"#{rgb[0]:02x}{rgb[1]:02x}{rgb[2]:02x}"


def color_for_duty(value):
    ratio = max(0.0, min(1.0, (value - DUTY_MINIMUM) / (DUTY_MAXIMUM - DUTY_MINIMUM)))
    low = (37, 99, 235)
    high = (239, 68, 68)
    rgb = tuple(int(low[i] + (high[i] - low[i]) * ratio) for i in range(3))
    return f"#{rgb[0]:02x}{rgb[1]:02x}{rgb[2]:02x}"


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


def pressure_summary(pressure_values):
    if len(pressure_values) >= 14:
        force_raw, force_mv, force_pressed = pressure_values[:3]
        encoder, button, motor_enabled, strength, mode, imu_status, imu_id = pressure_values[7:14]
        mode_names = {
            0: "quick",
            1: "fast",
            2: "adaptive",
            3: "slow",
            4: "very slow",
            5: "motors off",
        }
        imu_names = {0: "OK", 1: "I2C err", 2: "bad ID"}
        return (
            f"Force {force_raw:.0f} ADC / {force_mv:.0f} mV / P{force_pressed:.0f}    "
            f"Encoder {encoder:.0f} / {'pressed' if round(button) else 'released'}    "
            f"Motors {'on' if round(motor_enabled) else 'off'} {strength:.0f}%    "
            f"Mode {mode:.0f} {mode_names.get(int(mode), '')}    "
            f"IMU {imu_names.get(int(imu_status), str(int(imu_status)))} ID 0x{int(imu_id):02X}"
        )

    values = (list(pressure_values) + [0.0] * PRESSURE_VALUES_PER_FRAME)[:PRESSURE_VALUES_PER_FRAME]
    pc2_raw, pc2_mv, pc2_pressed, pc3_raw, pc3_mv, pc3_pressed, stream_enabled = values
    return (
        f"PC2 {pc2_raw:.0f} ADC / {pc2_mv:.0f} mV / P{pc2_pressed:.0f}    "
        f"PC3 {pc3_raw:.0f} ADC / {pc3_mv:.0f} mV / P{pc3_pressed:.0f}    "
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


class SensorPanel(tk.Frame):
    def __init__(self, parent, panel_number):
        super().__init__(parent, bg="#101010", highlightbackground="#dddddd",
                         highlightcolor="#dddddd", highlightthickness=2)
        self.panel_number = panel_number
        self.distance_cm = 0.0
        self.canvas = tk.Canvas(self, bg="#101010", highlightthickness=0, width=150, height=210)
        self.canvas.pack(fill="both", expand=True, padx=8, pady=8)
        self.canvas.bind("<Configure>", lambda _event: self.redraw())

    def update_values(self, values, minimum, maximum):
        readings = [value for row in values for value in row if value > minimum]
        self.distance_cm = min(readings) if readings else 0.0
        self.maximum_cm = max(1.0, maximum)
        self.redraw()

    def redraw(self):
        self.canvas.delete("all")
        width = max(1, self.canvas.winfo_width())
        height = max(1, self.canvas.winfo_height())
        center_x = width * 0.5
        base_y = height * 0.68
        max_radius = min(width * 0.42, height * 0.42)
        active = self.distance_cm > 0.0
        ratio = 0.0 if not active else max(0.0, min(1.0, self.distance_cm / self.maximum_cm))
        wave_color = color_for_value(self.distance_cm, 0.0, self.maximum_cm) if active else "#374151"

        sensor_colors = {
            1: "#2563eb",
            2: "#dc2626",
            3: "#facc15",
            4: "#16a34a",
        }
        badge_radius = 15
        self.canvas.create_oval(
            center_x - badge_radius,
            22 - badge_radius,
            center_x + badge_radius,
            22 + badge_radius,
            fill=sensor_colors.get(self.panel_number, "#94a3b8"),
            outline="#ffffff",
            width=2,
        )
        self.canvas.create_text(
            center_x,
            48,
            text=self.direction_label(),
            fill="#cbd5e1",
            font=("Segoe UI", 10, "bold"),
        )

        self.canvas.create_oval(
            center_x - 10,
            base_y - 10,
            center_x + 10,
            base_y + 10,
            fill="#f8fafc" if active else "#6b7280",
            outline="",
        )

        for index in range(1, 5):
            radius = max_radius * index / 4.0
            start = 35
            extent = 110
            color = wave_color if active and ratio >= (index - 1) / 4.0 else "#2f3642"
            self.canvas.create_arc(
                center_x - radius,
                base_y - radius,
                center_x + radius,
                base_y + radius,
                start=start,
                extent=extent,
                style=tk.ARC,
                outline=color,
                width=5 if active else 3,
            )

        if active:
            dot_radius = 8
            dot_y = base_y - max_radius * max(0.12, min(1.0, ratio))
            self.canvas.create_oval(
                center_x - dot_radius,
                dot_y - dot_radius,
                center_x + dot_radius,
                dot_y + dot_radius,
                fill=wave_color,
                outline="#ffffff",
                width=1,
            )

        self.canvas.create_text(
            center_x,
            height - 36,
            text=f"{self.distance_cm:.0f} cm" if active else "no echo",
            fill="#ffffff" if active else "#9ca3af",
            font=("Segoe UI", 20, "bold"),
        )

    def direction_label(self):
        labels = {
            1: "right side",
            2: "front",
            3: "left side",
            4: "back/top",
        }
        return labels.get(self.panel_number, "ultrasonic")


class MotorDutyPanel(tk.Frame):
    def __init__(self, parent):
        super().__init__(parent, bg="#0f0f0f")
        self.cells = []

        title = tk.Label(
            self,
            text="Motor duty / target sensor / target zone",
            bg="#0f0f0f",
            fg="#ffffff",
            font=("Segoe UI", 12, "bold"),
        )
        title.grid(row=0, column=0, columnspan=MOTOR_COUNT, sticky="w", pady=(0, 8))

        for motor in range(MOTOR_COUNT):
            self.grid_columnconfigure(motor, weight=1, uniform="motors")
            cell = tk.Label(
                self,
                text=f"M{motor + 1}\nDuty --\nTarget S--\nZone --",
                bg=color_for_duty(DUTY_MINIMUM),
                fg="#ffffff",
                font=("Segoe UI", 9, "bold"),
                width=10,
                height=5,
                borderwidth=1,
                relief="solid",
                justify="center",
            )
            cell.grid(row=1, column=motor, sticky="nsew", padx=5)
            self.cells.append(cell)

    def update_values(self, duty_values, target_sensor_values, target_zone_values):
        for motor, duty in enumerate(duty_values):
            self.cells[motor].configure(
                text=(
                    f"M{motor + 1}\n"
                    f"Duty {duty:.0f}\n"
                    f"Target S{target_sensor_values[motor]:.0f}\n"
                    f"Zone {target_zone_values[motor]:.0f}"
                ),
                bg=color_for_duty(duty),
            )


class ImuPanel(tk.Frame):
    def __init__(self, parent):
        super().__init__(parent, bg="#0f0f0f")
        self.label = tk.Label(
            self,
            text="IMU: --",
            bg="#111827",
            fg="#ffffff",
            font=("Segoe UI", 10, "bold"),
            justify="left",
            anchor="w",
            padx=12,
            pady=8,
            borderwidth=1,
            relief="solid",
        )
        self.label.pack(fill="x")

    def update_values(self, imu_values):
        imu = imu_scaled_values(imu_values)
        status = "OK" if imu["ok"] else "missing"
        color = "#14532d" if imu["ok"] else "#7f1d1d"
        self.label.configure(
            text=(
                f"GY-521 / MPU-6050: {status}    "
                f"Accel g  X {imu['ax_g']:.2f}  Y {imu['ay_g']:.2f}  Z {imu['az_g']:.2f}    "
                f"Gyro dps  X {imu['gx_dps']:.1f}  Y {imu['gy_dps']:.1f}  Z {imu['gz_dps']:.1f}    "
                f"Temp {imu['temp_c']:.1f} C"
            ),
            bg=color,
        )


class PressurePanel(tk.Frame):
    def __init__(self, parent):
        super().__init__(parent, bg="#0f0f0f")
        self.label = tk.Label(
            self,
            text="Pressure: --",
            bg="#1f2937",
            fg="#ffffff",
            font=("Segoe UI", 10, "bold"),
            justify="left",
            anchor="w",
            padx=12,
            pady=8,
            borderwidth=1,
            relief="solid",
        )
        self.label.pack(fill="x")

    def update_values(self, pressure_values):
        values = (list(pressure_values) + [0.0] * PRESSURE_VALUES_PER_FRAME)[:PRESSURE_VALUES_PER_FRAME]
        pressed = bool(round(values[2])) or bool(round(values[5]))
        self.label.configure(
            text=f"STM32 controls: {pressure_summary(pressure_values)}",
            bg="#14532d" if pressed else "#1f2937",
        )


class SensorGui(tk.Tk):
    def __init__(self, port, baudrate, demo, stream_port=None, auto_start=False, geometry=None):
        super().__init__()
        self.title("STM32 Sensor Monitor")
        self.geometry(geometry or "1180x720")
        self.minsize(980, 620)
        self.configure(bg="#0f0f0f")

        self.port = tk.StringVar(value=port or self.default_port())
        self.baudrate = tk.IntVar(value=baudrate)
        self.stream_port = stream_port
        self.frame_number = 0
        self.demo_mode = tk.BooleanVar(value=demo)
        self.running = False
        self.reader = None
        self.last_frame_time = None
        self.pressure_detected = False
        self.stop_event = threading.Event()
        self.input_queue = queue.Queue()

        self.build_layout()
        self.after(50, self.process_queue)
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
        top = tk.Frame(self, bg="#0f0f0f")
        top.pack(fill="x", padx=48, pady=(28, 18))

        self.frame_label = tk.Label(
            top,
            text="Frame: #0",
            bg="#0f0f0f",
            fg="#ffffff",
            font=("Segoe UI", 18),
        )
        self.frame_label.pack()

        controls = tk.Frame(self, bg="#0f0f0f")
        controls.pack(fill="x", padx=48, pady=(0, 22))

        ttk.Label(controls, text="Port").pack(side="left")
        ttk.Entry(controls, textvariable=self.port, width=12).pack(side="left", padx=(6, 16))

        ttk.Label(controls, text="Baud").pack(side="left")
        ttk.Entry(controls, textvariable=self.baudrate, width=10).pack(side="left", padx=(6, 16))

        ttk.Checkbutton(controls, text="Demo data", variable=self.demo_mode).pack(side="left")

        self.status_label = tk.Label(
            controls,
            text="Idle",
            bg="#0f0f0f",
            fg="#d1d5db",
            font=("Segoe UI", 10),
        )
        self.status_label.pack(side="right")

        panel_wrap = tk.Frame(self, bg="#0f0f0f")
        panel_wrap.pack(fill="both", expand=True, padx=48, pady=(0, 26))

        for column in range(SENSOR_COUNT):
            panel_wrap.grid_columnconfigure(column, weight=1, uniform="panels")
        panel_wrap.grid_rowconfigure(0, weight=1)

        self.panels = []
        for index in range(SENSOR_COUNT):
            panel = SensorPanel(panel_wrap, index + 1)
            panel.grid(row=0, column=index, sticky="nsew", padx=9)
            self.panels.append(panel)

        self.motor_panel = MotorDutyPanel(self)
        self.motor_panel.pack(fill="x", padx=48, pady=(0, 12))

        self.imu_panel = ImuPanel(self)
        self.imu_panel.pack(fill="x", padx=48, pady=(0, 8))

        self.pressure_panel = PressurePanel(self)
        self.pressure_panel.pack(fill="x", padx=48, pady=(0, 20))

        bottom = tk.Frame(self, bg="#0f0f0f")
        bottom.pack(fill="x", padx=48, pady=(0, 32))
        bottom.grid_columnconfigure(0, weight=1)
        bottom.grid_columnconfigure(1, weight=1)

        self.start_button = tk.Button(
            bottom,
            text="start",
            command=self.start,
            bg="#111111",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 16),
            width=12,
            relief="solid",
            borderwidth=2,
        )
        self.start_button.grid(row=0, column=0, padx=60)

        self.stop_button = tk.Button(
            bottom,
            text="stop",
            command=self.stop,
            bg="#111111",
            fg="#ffffff",
            activebackground="#1f2937",
            activeforeground="#ffffff",
            font=("Segoe UI", 16),
            width=12,
            relief="solid",
            borderwidth=2,
            state="disabled",
        )
        self.stop_button.grid(row=0, column=1, padx=60)

    def start(self):
        if self.running:
            return

        try:
            baudrate = parse_int_var(self.baudrate, "Baud", minimum=1)
        except ValueError as exc:
            messagebox.showerror("Invalid settings", str(exc))
            self.status_label.configure(text=str(exc))
            return

        self.running = True
        self.frame_number = 0
        self.last_frame_time = None
        self.pressure_detected = False
        self.stop_event.clear()
        self.start_button.configure(state="disabled")
        self.stop_button.configure(state="normal")

        if self.demo_mode.get():
            self.status_label.configure(text="Demo data running")
            self.after(100, self.emit_demo_frame)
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
        self.status_label.configure(text="Pressure not detected. Stopped")

    def emit_demo_frame(self):
        if not self.running or not self.demo_mode.get():
            return

        panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values = parse_sensor_line(demo_stm32_frame())
        self.update_frame(panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values)
        self.after(250, self.emit_demo_frame)

    def process_queue(self):
        while True:
            try:
                message_type, payload = self.input_queue.get_nowait()
            except queue.Empty:
                break

            if message_type == "line":
                try:
                    panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values = parse_sensor_line(payload)
                except ValueError as exc:
                    if str(exc) == "status line":
                        self.status_label.configure(text=payload)
                        continue
                    self.status_label.configure(text=f"Bad frame: {exc}")
                    continue
                self.last_frame_time = time.time()
                self.pressure_detected = True
                self.status_label.configure(text="Pressure detected")
                self.update_frame(panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values)
            elif message_type == "status":
                self.status_label.configure(text=payload)
            elif message_type == "error":
                self.status_label.configure(text=payload)
                messagebox.showerror("Serial error", payload)
                self.stop()

        self.update_pressure_status_from_timeout()
        self.after(50, self.process_queue)

    def update_pressure_status_from_timeout(self):
        if not self.running or self.demo_mode.get() or not self.pressure_detected:
            return

        if self.last_frame_time is None:
            return

        if time.time() - self.last_frame_time >= PRESSURE_LOST_TIMEOUT_SECONDS:
            self.pressure_detected = False
            self.status_label.configure(text="Pressure not detected")

    def update_frame(self, panels, duty_values, target_sensor_values, target_zone_values, imu_values, pressure_values):
        minimum = VL53L5CX_MIN_RANGE_CM
        maximum = panels_max_value(panels, minimum + 1.0)

        self.frame_number += 1
        self.frame_label.configure(text=f"Frame: #{self.frame_number}")
        for panel, values in zip(self.panels, panels):
            panel.update_values(values, minimum, maximum)
        self.motor_panel.update_values(duty_values, target_sensor_values, target_zone_values)
        self.imu_panel.update_values(imu_values)
        self.pressure_panel.update_values(pressure_values)


def main():
    parser = argparse.ArgumentParser(description="STM32 sensor data GUI")
    parser.add_argument("--port", default=None, help="Serial port, for example COM13. Defaults to COM13 when available.")
    parser.add_argument("--baud", type=int, default=STM32_BAUD, help="Serial baud rate")
    parser.add_argument("--demo", action="store_true", help="Run without hardware using generated data")
    parser.add_argument("--stream-port", type=int, help="Local shared stream port from the app switcher")
    parser.add_argument("--auto-start", action="store_true", help="Start immediately after opening")
    parser.add_argument("--geometry", help="Tk window geometry, for example 960x540+0+0")
    args = parser.parse_args()

    app = SensorGui(args.port, args.baud, args.demo, args.stream_port, args.auto_start, args.geometry)
    app.mainloop()


if __name__ == "__main__":
    main()
