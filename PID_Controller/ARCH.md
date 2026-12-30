# Project Architecture

## Project Overview
- Project objective
- Hardware:
  - ESP32 DevKit V1
  - HW-290 IMU
  - ESC and brushless motor (A2212 1400KV)
- Control objective: Single-axis stabilization



# Current Dependency Map

![Target Dependency Map](docs/images/architecture_dependency_map.png)

## .1 Direct Dependencies

- main.cpp includes Imu.h, PidController.h and Ledc.h.
- WifiControl.h is currently not included in main.cpp.
- Imu.cpp depends on Imu.h, Arduino.h, Wire.h and math.h.
- PidController.cpp depends on PidController.h.
- Ledc.cpp depends on Ledc.h and Arduino.h.
- WifiControl.cpp depends on WifiControl.h, Arduino.h,
  WebServer.h, WiFi.h, PidController.h and standard libraries.

## .2 Data Dependencies

- Main receives ImuSample from the IMU.
- PID receives measured angle and dt from Main.
- Main receives PID output.
- Main calculates motor mixing.
- LEDC receives motor pulse commands.
- Wi-Fi stages PID gains, setpoint and arm requests.
- Main is responsible for consuming Wi-Fi commands.
- WifiTelemetry provides a structure for telemetry transmission.

## .3 Execution Dependencies

1. Initialize LEDC.
2. Initialize IMU.
3. Calibrate IMU.
4. Initialize PID.
5. Start Wi-Fi.
6. Execute sensor acquisition.
7. Execute PID calculation.
8. Apply motor output.
9. Update telemetry and logging.

Note: This is the intended integration sequence.
The current implementation is incomplete.

