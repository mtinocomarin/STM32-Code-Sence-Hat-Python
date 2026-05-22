# STM32 Code Sense Hat Python

Python desktop tools for visualizing and testing an STM32-based sense hat prototype. The project includes a modern STM32 Ultra dashboard plus recreated 415-style GUI views for distance, location, hat orientation, 3D orientation, calibration, and source-code flowcharting.

## Features

- STM32 serial dashboard for the current NUCLEO-L476RG hat firmware.
- Shared app switcher that can launch the visual GUIs from one window.
- Fake/demo data mode for testing the UI without hardware connected.
- Support for the STM32 UART row used by the current firmware:

```text
cm,s1,s2,s3,s4,encoder,button,motor_enabled,motor_strength,filter_mode,imu_status,imu_id,ax,ay,az,gx,gy,gz,h1,h2,h3,h4,h5,h6,h7,h8,force
```

- 415-style views adapted to four ultrasonic sensors by expanding each reading into a 4x4 visual panel.
- Localhost serial broadcast hub so multiple GUI windows can receive the same STM32 stream without fighting over the COM port.

## Hardware Assumptions

- NUCLEO-L476RG or compatible STM32 board.
- 4 ultrasonic distance sensors.
- Rotary encoder with button.
- GY-521 / MPU-6050 IMU.
- 8 haptic motor PWM outputs.
- 1 force sensor on A4 / PC1.
- Serial baud rate: `250000`.

The default serial port in the GUIs is `COM13`; change it in the launcher or pass `--port` when running individual tools.

## Requirements

- Python 3.12 or newer recommended.
- Tkinter, included with most standard Python installs on Windows.
- PySerial.

Install dependencies:

```powershell
python -m pip install -r requirements_stm32_ultra.txt
```

## Quick Start

Run the STM32 Ultra dashboard:

```powershell
.\run_stm32_ultra_gui.bat
```

Or run it directly:

```powershell
python stm32_ultra_gui.py
```

Launch the 415-style app switcher:

```powershell
.\run_415python_app_switcher.bat
```

Or:

```powershell
python 415python_app_switcher.py
```

In the app switcher, enable `Demo data` to animate the views without connecting an STM32 board.

## Main Files

- `stm32_ultra_gui.py` - current STM32 dashboard.
- `415python_app_switcher.py` - launcher for the 415-style visual tools.
- `stm32_stream_hub.py` - shared serial reader and localhost broadcaster.
- `stm32_ultra_adapter.py` - parser and adapter for current STM32 UART rows.
- `415python.py` - grid monitor.
- `415python_location_gui.py` - 2D location view.
- `415python_hat_orientation_gui.py` - hat orientation view.
- `415python_3d_hat_gui.py` - 3D hat visualization.
- `415python_single_sensor_calibration_gui.py` - calibration heatmap.
- `415python_code_flow_gui.py` - source-code flowchart generator.

## Notes

Generated logs are written under `gui_logs/`, and generated flowchart exports are written under `generated_flowcharts/`. These folders are ignored by git.
