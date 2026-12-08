from collections import deque
import csv
from pathlib import Path
import re
import time

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import serial

PORT = "COM9"
BAUD_RATE = 115200
WINDOW_SIZE = 200
PLOT_INTERVAL_MS = 20

LINE_PATTERN = re.compile(
    r"RawGyroRate:([+-]?\d+(?:\.\d+)?)\s+FilteredRate:([+-]?\d+(?:\.\d+)?)"
)


def main() -> None:
    log_path = Path(__file__).resolve().parent / "imu_log.csv"

    raw_samples = deque([0.0] * WINDOW_SIZE, maxlen=WINDOW_SIZE)
    filtered_samples = deque([0.0] * WINDOW_SIZE, maxlen=WINDOW_SIZE)

    fig, axis = plt.subplots()
    (raw_line,) = axis.plot(raw_samples, label="Raw Gyro (°/s)", alpha=0.6)
    (filtered_line,) = axis.plot(
        filtered_samples, label="Kalman Filtered (°/s)", linewidth=2
    )
    axis.set_ylim(-100, 100)
    axis.set_xlabel("Samples")
    axis.set_ylabel("Angular Rate (°/s)")
    axis.set_title("HW-290 Raw vs. Kalman Filtered Gyro Rate")
    axis.legend(loc="upper right")
    axis.grid(True)

    start_time = time.monotonic()

    with (
        serial.Serial(PORT, BAUD_RATE, timeout=0.1) as ser,
        log_path.open("w", newline="", encoding="utf-8") as log_file,
    ):
        time.sleep(1.5)
        ser.reset_input_buffer()

        csv_writer = csv.writer(log_file)
        csv_writer.writerow(["elapsed_s", "raw_gyro_dps", "filtered_gyro_dps"])

        def update_plot(_frame):
            while ser.in_waiting > 0:
                raw_bytes = ser.readline()
                line = raw_bytes.decode("utf-8", errors="ignore").strip()
                match = LINE_PATTERN.search(line)
                if match:
                    raw_dps = float(match.group(1))
                    filtered_dps = float(match.group(2))
                    raw_samples.append(raw_dps)
                    filtered_samples.append(filtered_dps)
                    csv_writer.writerow(
                        [
                            round(time.monotonic() - start_time, 4),
                            raw_dps,
                            filtered_dps,
                        ]
                    )

            raw_line.set_ydata(raw_samples)
            filtered_line.set_ydata(filtered_samples)
            return raw_line, filtered_line

        _anim = animation.FuncAnimation(
            fig,
            update_plot,
            interval=PLOT_INTERVAL_MS,
            blit=True,
            cache_frame_data=False,
        )

        plt.show()


if __name__ == "__main__":
    main()