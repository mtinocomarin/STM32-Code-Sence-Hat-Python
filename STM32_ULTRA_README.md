STM32 Ultra GUI
===============

This GUI is for the current NUCLEO-L476RG hat firmware, not the older 415
sensor-array GUIs in this folder.

Run:

    run_stm32_ultra_gui.bat

Click "Fake Data" to animate the dashboard without a connected STM32 board.

Or launch the recreated 415-style GUIs:

    python 415python_app_switcher.py

Serial settings:

    250000 baud

Expected UART row:

    cm,s1,s2,s3,s4,encoder,button,motor_enabled,motor_strength,filter_mode,imu_status,imu_id,ax,ay,az,gx,gy,gz,h1,h2,h3,h4,h5,h6,h7,h8,force

Current hardware shown:

    4 ultrasonic sensors
    rotary encoder and button mode
    GY-521 / MPU-6050
    8 haptic motor PWM outputs
    1 force sensor on A4 / PC1

The 415-style grid, 2D location, hat orientation, 3D hat, and calibration
windows now accept the same STM32 UART row. The adapter expands each of the
four ultrasonic readings into a 4x4 visual panel so the windows keep the
original look while using the current STM32 firmware data.

The app switcher's "open all visual GUIs" button starts one shared serial
reader and broadcasts the STM32 rows to every GUI over localhost. This avoids
the normal Windows COM-port limit where only one process can open the board at
a time. Leave the switcher open while the shared windows are running.
