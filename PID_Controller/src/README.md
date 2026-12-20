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


TO DOs:
- check datasheet for config values
- attach the .py file for raw vs filtered data graph
- calibrate zero rate bias on active testbench
- update .gitignore
- keep README updated
- PID files (update main.cpp)
- Ledc files(update main.cpp)
- WIFI (update main.cpp)
- Configurator