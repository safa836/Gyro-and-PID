from collections import deque
import csv
import signal
import sys
import time
from pathlib import Path
import re

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import serial


PORT = "COM9"
BAUD_RATE = 115200
WINDOW_SIZE = 400
PLOT_INTERVAL_MS = 100
LOG_FILE_NAME = "imu_log.csv"

# Matches main.cpp LogImuSample() output:
#   RawAccelDeg:12.34	FilteredDeg:11.90	GyroDps:45.67
LINE_PATTERN = re.compile(
    r"RawAccelDeg:([+-]?\d+(?:\.\d+)?)\s+"
    r"FilteredDeg:([+-]?\d+(?:\.\d+)?)\s+"
    r"GyroDps:([+-]?\d+(?:\.\d+)?)"
)

running = True


def _stop_handler(signum, frame):
    global running
    running = False


signal.signal(signal.SIGINT, _stop_handler)


def main() -> None:
    log_path = Path(__file__).resolve().parent / LOG_FILE_NAME

    raw_angle = deque([0.0] * WINDOW_SIZE, maxlen=WINDOW_SIZE)
    filtered_angle = deque([0.0] * WINDOW_SIZE, maxlen=WINDOW_SIZE)
    gyro_rate = deque([0.0] * WINDOW_SIZE, maxlen=WINDOW_SIZE)

    fig, (ax_angle, ax_gyro) = plt.subplots(
        2, 1, sharex=True, figsize=(10, 6),
        gridspec_kw={"height_ratios": [2, 1]},
    )
    fig.suptitle("MPU6050 Raw vs. Kalman-Filtered Tilt Angle")

    # Top subplot: raw vs filtered angle (the "raw vs filtered" graph)
    (raw_line,) = ax_angle.plot(raw_angle, label="Raw Accel Angle (deg)", alpha=0.45)
    (filt_line,) = ax_angle.plot(
        filtered_angle, label="Kalman Filtered Angle (deg)", linewidth=2
    )
    ax_angle.set_ylabel("Angle (deg)")
    ax_angle.set_title("Raw vs. Filtered Tilt Angle")
    ax_angle.legend(loc="upper right")
    ax_angle.grid(True)

    # Bottom subplot: calibrated gyro rate (extra context for PID tuning)
    (gyro_line,) = ax_gyro.plot(
        gyro_rate, label="Gyro Rate (deg/s)", color="tab:orange", alpha=0.7
    )
    ax_gyro.set_ylabel("Rate (deg/s)")
    ax_gyro.set_xlabel("Samples")
    ax_gyro.set_title("Calibrated Gyro Rate")
    ax_gyro.legend(loc="upper right")
    ax_gyro.grid(True)

    fig.tight_layout(rect=[0, 0.03, 1, 0.95])

    start_time = time.monotonic()

    try:
        with (
            serial.Serial(PORT, BAUD_RATE, timeout=0.1) as ser,
            log_path.open("w", newline="", encoding="utf-8") as log_file,
        ):
            time.sleep(1.5)  # let the ESP32 finish reset + calibration
            ser.reset_input_buffer()

            csv_writer = csv.writer(log_file)
            csv_writer.writerow(
                ["elapsed_s", "raw_accel_deg", "filtered_angle_deg", "gyro_dps"]
            )

            def update_plot(_frame):
                if not running:
                    plt.close(fig)
                    return raw_line, filt_line, gyro_line

                while ser.in_waiting > 0:
                    try:
                        raw_bytes = ser.readline()
                        line = raw_bytes.decode("utf-8", errors="ignore").strip()
                    except (UnicodeDecodeError, serial.SerialException):
                        continue

                    match = LINE_PATTERN.search(line)
                    if not match:
                        continue

                    raw_deg = float(match.group(1))
                    filt_deg = float(match.group(2))
                    gyro_dps = float(match.group(3))

                    raw_angle.append(raw_deg)
                    filtered_angle.append(filt_deg)
                    gyro_rate.append(gyro_dps)

                    csv_writer.writerow(
                        [
                            round(time.monotonic() - start_time, 4),
                            raw_deg,
                            filt_deg,
                            gyro_dps,
                        ]
                    )

                raw_line.set_ydata(raw_angle)
                filt_line.set_ydata(filtered_angle)
                gyro_line.set_ydata(gyro_rate)

                ax_angle.relim()
                ax_angle.autoscale_view(scalex=False, scaley=True)
                ax_gyro.relim()
                ax_gyro.autoscale_view(scalex=False, scaley=True)

                return raw_line, filt_line, gyro_line

            _anim = animation.FuncAnimation(
                fig,
                update_plot,
                interval=PLOT_INTERVAL_MS,
                blit=False,
                cache_frame_data=False,
            )

            plt.show()

    except serial.SerialException as exc:
        print(f"Could not open serial port {PORT}: {exc}")
        print(
            "Check the COM port above, and close the Arduino Serial Monitor "
            "(only one program can use the port at a time)."
        )
        sys.exit(1)
    finally:
        print(f"Log saved to: {log_path}")


if __name__ == "__main__":
    main()
