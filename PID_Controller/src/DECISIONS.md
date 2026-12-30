Decisions made throughout this project:

## IMU

`SimpleKalmanFilter`
* Complications: Strictly 1D (no velocity/motion model, causing lag on fast changes), sensitive to manual e_mea/q tuning, assumes static noise/sample rates, and does not fuse multiple sensors or reject outliers.
**Decided not to use for now.**

* named sensor registers (0x6B, 0x3B) as constants rather than raw magic numbers.

* reads all six axes (ax, ay, az, gx, gy, gz), computing tilt angle from gravity, and fusing gyro and accelerometer signals so single-axis **(x axis)** stabilization has both angle and rate context.

* used non-blocking millis() timing with measured dt instead of fixed-loop assumptions or blocking delays.

* zero-rate bias will be calibrated on the active testbench axis while stationary

* avoided zeroing out the accelerometer's gravity signal


# PID
* Use a file-local ClampFloat helper in PidController.cpp for bounds checking instead of duplicating clamp logic.
* Reject non-positive or stalled dtSec values
* only apply SetOutputLimits when minOutput <= maxOutput
* integral_ symmetrically to [-maxIntegral_, +maxIntegral_] and force integral_ = 0.0f when maxIntegral_ <= 0.0f
* Compute d from changes gated by hasPrevMeasurement_ to avoid setpoint-kick and startup/reset spikes.
* clamp the combined output of p + i + d to [minOutput_, maxOutput_] before returning.

# LEDC
* decided to go for a single output instance instantiated twice and then synced rather than two outputs.
* Keep ESC throttle endpoint calibration (1000–2000 µs) in a separate one-time bench sketch with propellers removed.
* the motors(in this project, two) have slightly different PWM-to-RPM curve so we give the two motors the same throttle range intead.
* kArmedIdlePulseUs is set near and above the highest (will soon be measured)
* a calibration code separate from the main.cpp kept in the tools file.
* MotorRightPin = 19 and MotorLeftPin = 18


# Wifi-Control

* Default to Access Point (kAccessPoint) mode while supporting Station (kStation) mode with optional AP fallback (fallbackToAp).
* Network handlers only stage pending gains, setpoint, and arm requests; main.cpp consumes them via Consume*()
* Parse incoming numbers with ParseFiniteFloat() to reject NaN/Inf, malformed strings, and out-of-range gains or setpoints before staging.
* Non-blocking, pull-based telemetry


TO DOs:
- check datasheet for config values (accelScaleLsbPerG)
- ~~attach the .py file for raw vs filtered data graph~~ ran into a bug
- calibrate zero rate bias on active testbench
- update .gitignore
- keep README updated
- ~~PID files~~(update main.cpp)
- Ledc files(update main.cpp)
- WIFI (update main.cpp)
- Configurator