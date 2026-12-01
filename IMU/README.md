# BNO080 rover IMU

This standalone ESP32-S3 sketch owns the BNO080 I2C bus. A Jetson Orin Nano reads the ESP32 USB-to-UART adapter at 460800 baud and publishes ROS 2 Humble sensor_msgs/Imu on /imu/data. Use a dedicated IMU ESP32 for this sketch. Uploading it to the motor controller replaces its firmware, and the IMU control watchdog can reboot its MCU.

## Wiring and configuration

| BNO080 module | ESP32-S3 |
|---|---|
| 3.3 V and GND | 3V3 and common ground |
| SDA | GPIO 1 |
| SCL | GPIO 2 |
| Active-low INT | GPIO 14 |

These proposed pins are free in the repository pin map. Check the actual board schematic and rover harness before wiring. Select I2C mode per the breakout markings, provide SDA/SCL pull-ups to 3.3 V, and select either address strap (0x4A or 0x4B). Leave reset in its module-defined inactive state. Use a short bus and check pull-ups already fitted on the breakout. The Jetson connects over USB to the ESP32 UART bridge. Use the board's UART console connector with the default build.

The firmware requests Game Rotation Vector, calibrated gyro and calibrated accel every 10 ms. The separate gravity-removed report is disabled. Accelerometer output includes gravity (about +9.81 m/s² along the up axis at rest on Earth). Components are expressed in the mounted sensor frame. Define the measured static transform to base_link. Gyro units are rad/s. The nominal ±8 g and ±2000 degrees/s limits are used for plausibility checking. These reports have no host full-scale selector in the selected library.

SH-2 performs dynamic accel/gyro calibration and the firmware reads back the enabled mask. Debug output shows orientation, gyro and accel report accuracy (0 unreliable, 1 low, 2 medium, 3 high). Relative yaw has an arbitrary initial reference, accumulates gyro drift, and can change reference after a reset. Configure localization for relative orientation or yaw rate according to its estimator model. Absolute magnetic heading is unavailable. The repository contains no downstream localization configuration to audit.

Acquisition checks INT, validates reports and joins three fresh readings within 10 ms of ESP32 receipt. CRC32 protects the serial hop. Output sequence gaps, rejected reports, dropped data and observed output Hz appear in the bridge log. Internal SH-2 report sequence gaps are counted separately from serial loss. An absent stream for 250 ms triggers reprobe and report setup. Wire transactions have a 20 ms timeout. Startup and recovery use synchronous library calls, bounded by a three-second restart timer. ESP32 timestamps measure callback receipt. ROS headers use Jetson receipt time. Neither measures the precise sensor conversion time. ROS covariance arrays are zero (unknown).

## Build and run

From the repository root, with the Espressif Arduino boards index configured:

```sh
arduino-cli core install esp32:esp32@3.3.4
arduino-cli lib install "SparkFun BNO08x Cortex Based IMU@1.0.6"
arduino-cli compile --fqbn esp32:esp32:esp32s3 IMU
python3 -B -m unittest discover -s IMU -v
```

On a confirmed dedicated ESP32-S3, use Arduino IDE Upload or arduino-cli upload with the board FQBN and its port after compiling with --export-binaries. On Ubuntu 22.04 with ROS Humble installed:

```sh
sudo apt install python3-serial ros-humble-rclpy ros-humble-sensor-msgs
source /opt/ros/humble/setup.bash
ls -l /dev/serial/by-id/
python3 IMU/bridge.py /dev/serial/by-id/YOUR_ESP32_UART
```

## Rover validation record

Run these checks on the mounted rover and record results with the bus speed, board model, module address, and firmware revision.

| Check | Measurement |
|---|---|
| Stationary and calibration | Hold still for gyro calibration. Rest on several faces for accel calibration. Record accuracy fields, stationary gyro mean and standard deviation, accel magnitude, and the change in orientation over time. |
| Quaternion and angles | Check quaternion norm and finite values throughout a run. Compare roll and pitch with known fixture angles. Rotate by a measured yaw increment and check sign and magnitude in the mounted frame. |
| Ten-minute yaw drift | Fix the sensor in place, record 600 s after warm-up and calibration, unwrap successive yaw differences across ±180 degrees, and report total degrees and degrees/minute. Repeat after motor warm-up. |
| Rate and transport | At 100 kHz record output Hz, counters, sequence continuity and gaps at idle and under Jetson load. Disconnect and reconnect the IMU, then reset it. Check that publication stops, resumes with fresh samples and calibration status returns. Repeat using each address strap. |
| Vibration and interference | With the rover restrained, compare motors off, several motor speeds, and direction changes. Record attitude excursions, accel/gyro noise, gaps and resets. Check 3.3 V, SDA/SCL rise times and clock stretching under load. |
| Optional 400 kHz | First establish a reliable 100 kHz baseline. Change busHz to 400000 for a bench trial, rebuild, and repeat under motor load. Use 400 kHz on the rover only after the rate, error and recovery measurements pass. |
| ROS and localization | Use the commands below to inspect QoS, subscribers, frame, units, timestamps and rate. Inspect each localization subscriber and its launch parameters for magnetic heading, declination, absolute yaw assumptions and other heading sources. |

```sh
ros2 topic hz /imu/data
ros2 topic echo /imu/data --once --qos-reliability best_effort
ros2 topic info -v /imu/data
ros2 bag record /imu/data
```

[Module reference](https://store.roboticsbd.com/sensors/3853-bno080-9-axis-imu-module-gyroscope-accelerometer-magnetometer-motion-sensor-robotics-bangladesh.html) and [SparkFun library source](https://github.com/sparkfun/SparkFun_BNO08x_Arduino_Library).
