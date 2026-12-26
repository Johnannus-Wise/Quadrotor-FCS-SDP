# Quadrotor Flight Control System

Flight controller firmware for a quadrotor, written in C++ for the ESP32. It reads the sensors, estimates attitude and altitude, runs the control loops, and drives four ESCs. The sensor drivers, attitude filter, PID controllers and CRSF parser are all written for this project rather than taken from libraries.

This is a Senior Design Project.

> **Status: bench-tested only.** The firmware has not been flown freely. Remove the propellers before powering the motors, and read [Known limitations](#known-limitations) first.

## Features

- **Attitude estimation:** quaternion Mahony filter with gyro bias correction. Accelerometer correction is skipped when the measured acceleration is more than 15% away from 1 g.
- **Cascaded control:** roll and pitch angle loops feed roll and pitch rate loops, alongside yaw rate and altitude loops.
- **Altitude estimation:** compensated BMP388 pressure, converted to altitude and passed through spike rejection, two smoothing stages, thermal drift correction and a 5 cm dead-band.
- **Radio link:** CRSF receiver input with CRC checking. Attitude, altitude and battery telemetry go back to the transmitter.
- **Wi-Fi tuning page:** change PID and Mahony gains from a browser and watch live telemetry.
- **Logging tools:** scripts that save Wi-Fi or serial telemetry to CSV.

## Hardware

| Part | Details |
| --- | --- |
| Microcontroller | ESP32 DevKit V1 |
| IMU | ICM-45686 breakout, I2C address `0x68`, ±4 g and ±500 °/s |
| Barometer | BMP388 breakout, I2C address `0x76` |
| Receiver | RadioMaster RP3, CRSF at 416666 baud |
| ESCs | Four, 1–2 ms PWM at 500 Hz |
| Battery | 4S LiPo, measured through a 10.03 kΩ / 990 Ω divider |

![Hardware diagram: battery and buck converter powering an ESP32, a CRSF receiver, two I2C sensors and four ESCs with motors](figures/Quadrotor_FCS_Hardware_Components_Diagram.png)

*Power, data and control connections. The sensors take 5 V because they are breakout boards with onboard regulators; do not connect 5 V to a bare sensor chip.*

### Pin map

| Function | GPIO |
| --- | --- |
| I2C SDA / SCL | 21 / 22 |
| CRSF RX / TX | 16 / 17 |
| Front-left motor | 32 |
| Front-right motor | 25 |
| Rear-right motor | 26 |
| Rear-left motor | 33 |
| Battery voltage | 36 |

Pins and limits are set in [`include/config.h`](include/config.h).

## Sensor pipelines

![Attitude pipeline: IMU, hardware anti-alias filter, 30 Hz accelerometer low-pass filter, Mahony filter, pitch and roll](figures/ICM45686_Filtering_Pipeline.jpg)

*Attitude: only the accelerometer is low-pass filtered in software. The gyroscope goes straight to the Mahony filter.*

![Altitude pipeline: barometer, hardware IIR filter, ISA formula, median of 3, two EMA stages, thermal drift correction, hysteresis gate, altitude](figures/BMP388_Filtering_Pipeline.jpg)

*Altitude: each 50 Hz pressure reading passes through every stage in order.*

## Control structure

```text
Roll/pitch stick → Angle PID → Rate PID ─┐
Yaw stick ───────────────────→ Rate PID ─┼→ Motor mixer → 4 × ESC
Throttle stick → direct or Altitude PID ─┘
```

Roll and pitch commands are limited to ±10°, and yaw rate to ±10 °/s.

![Control design: roll and pitch angle loops feeding rate loops, with yaw rate and altitude loops, into the motor mixer](figures/FCS_Control_Algorithm%20Block%20Diagram.jpg)

*Flight control design.*

## Getting started

You need [PlatformIO](https://platformio.org/) and an ESP32 DevKit V1. `platformio.ini` pins the platform to Arduino-ESP32 core 3.3.2, which PlatformIO downloads on the first build. The code does not compile on core 2.x.

1. Clone the repository:

   ```bash
   git clone https://github.com/Johnannus-Wise/Quadrotor-FCS-SDP.git
   cd Quadrotor-FCS-SDP
   ```

2. Set your Wi-Fi name and password in `src/wifi_server.cpp`. Do not commit them.
3. Set `upload_port` in `platformio.ini` to your board's port.
4. Build, upload and open the serial monitor:

   ```bash
   pio run --target upload
   pio device monitor
   ```

Keep the board still while it starts, because it samples the reference pressure. If Wi-Fi does not connect within 15 seconds, it continues without the web page.

## Transmitter switches

Channel numbers count from 1. Low and high refer to the raw CRSF channel value.

| Channel | Position | Action |
| --- | --- | --- |
| 5 | Low / high | Armed / disarmed |
| 6 | Low | Angle control with manual throttle |
| 6 | Middle | Altitude hold (incomplete) |
| 6 | High | Throttle stick sets target altitude, 1–20 m |
| 7 | Low while armed | Throttle goes straight to all motors, with no stabilization |
| 7 | Low while disarmed | ESC calibration |
| 7 | High | Normal operation |

![State machine design: disarmed, calibration and armed states, with manual throttle, hover and variable altitude modes](figures/FCS_State_Machines%20Block%20Diagram.jpg)

*Flight mode design. Not shown: direct throttle mode (armed, channel 7 low), which sends the throttle straight to all motors with no stabilization.*

## Tuning and logging

Open the IP address printed on the serial monitor to reach the tuning page. Gains changed there are lost on restart. To keep them, edit the defaults in `src/globals.cpp`.

To log telemetry over Wi-Fi at 10 Hz for 30 seconds:

```bash
pip install requests
python telemetry_logger.py -i <board-ip> -f 10 -d 30 -o flight.csv
```

`status_logger.py` (needs `pyserial`) and `logger.c` (Windows) log from the serial port instead. Set the port and baud rate at the top of the file to match your board; the firmware uses 460800. They record only the values that `flightLog()` in `src/utils.cpp` is set to print.

## Bench tests

Ground tests covered sensor drift, altitude and attitude accuracy, motor vibration and control response. They were run before the current loop timing and filter changes, so they need repeating. See [`test_data/`](test_data/README.md) for the method, results and raw data.

## Known limitations

- **No failsafe:** if the radio link drops, the last received command stays active.
- **Arming at startup:** the firmware treats itself as armed until the first valid radio packet arrives.
- **Altitude hold is incomplete:** its target stays at 0 m instead of the current altitude, so selecting it in the air would command a descent.
- **Default gains are not flight-tuned:** the yaw rate gains are zero.
- **Loop rates are targets:** the IMU and rate loops aim for 3.2 kHz and the angle and altitude loops for 50 Hz. The serial log prints the measured IMU rate once a second.
- **Altitude readings drift:** in a 10-minute stationary test, the altitude reading fell by 0.63 m.
- **The tuning page has no login:** anyone on the same network can change the gains.

## Project layout

| Path | Contents |
| --- | --- |
| `src/main.cpp` | Startup, main loop, arming |
| `src/icm45686.cpp` | IMU driver and Mahony filter |
| `src/bmp388.cpp` | Barometer driver and altitude filtering |
| `src/motors.cpp` | Control loops, flight modes, motor mixing |
| `include/pid.h` | PID controller |
| `src/receiver.cpp` | CRSF input, telemetry, battery reading |
| `src/wifi_server.cpp` | Tuning page and telemetry endpoint |
| `src/globals.cpp` | Shared state, loop rates, default gains |
| `test_data/` | Bench test workbooks and results |
