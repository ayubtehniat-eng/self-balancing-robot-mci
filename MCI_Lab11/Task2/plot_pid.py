#!/usr/bin/env python3
# Live plot of the balance loop, plus a CSV log for the report.
# Works with ANY print mode, so a reflash is not needed:
#   PLOT_MODE 0 : acc=  1.23 gyro= ... filt= ... rate= ... | PID=  4.5% ARMED
#   PLOT_MODE 1 : acc,gyro,filtered
#   PLOT_MODE 2 : acc,gyro,filtered,pid_output,armed

import csv
import os
import re
import time
from collections import deque

import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation

PORT = os.environ.get("PORT", "/dev/ttyUSB0")   # V2 board + USB module
BAUD = 115200
SAMPLE_S = 0.05           # one line every 50 ms
WINDOW = 200              # 10 s on screen

# text mode: pull the number after each label
TEXT_RE = {
    "acc":  re.compile(r"acc=\s*(-?[\d.]+)"),
    "gyro": re.compile(r"gyro=\s*(-?[\d.]+)"),
    "filt": re.compile(r"filt=\s*(-?[\d.]+)"),
    "rate": re.compile(r"rate=\s*(-?[\d.]+)"),
    "pid":  re.compile(r"PID=\s*(-?[\d.]+)"),
}


def parse(line):
    """Return (acc, angle, rate, pid, armed) or None. Missing values are None."""
    if "acc=" in line:                                   # PLOT_MODE 0
        vals = {}
        for key, rx in TEXT_RE.items():
            m = rx.search(line)
            vals[key] = float(m.group(1)) if m else None
        if vals["filt"] is None:
            return None
        return (vals["acc"], vals["filt"], vals["rate"], vals["pid"],
                1 if "ARMED" in line else 0)

    parts = line.split(",")
    try:
        nums = [float(p) for p in parts]
    except ValueError:
        return None
    if len(nums) == 3:                                   # PLOT_MODE 1
        return (nums[0], nums[2], None, None, 0)
    if len(nums) >= 5:                                   # PLOT_MODE 2
        return (nums[0], nums[2], None, nums[3], int(nums[4]))
    return None


ser = serial.Serial(PORT, BAUD, timeout=0.1)
print(f"Reading {PORT} at {BAUD} baud")

log_name = time.strftime("balance_log_%Y%m%d_%H%M%S.csv")
log_file = open(log_name, "w", newline="")
log = csv.writer(log_file)
log.writerow(["t_s", "acc_deg", "angle_deg", "rate_dps", "pid_pct", "armed"])
print(f"Logging to {log_name}  (close the plot window to stop)")

t_data = deque(maxlen=WINDOW)
acc_data = deque(maxlen=WINDOW)
angle_data = deque(maxlen=WINDOW)
rate_data = deque(maxlen=WINDOW)
pid_data = deque(maxlen=WINDOW)
count = 0
raw_shown = 0
start = time.time()
warned = False

fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 8), sharex=True)


def update(_frame):
    global count, raw_shown, warned
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        if not line:
            continue
        if raw_shown < 5:                     # show what is arriving, for debugging
            print("RAW:", line)
            raw_shown += 1
        row = parse(line)
        if row is None:
            continue
        acc, angle, rate, pid, armed = row
        t = count * SAMPLE_S
        count += 1
        log.writerow([f"{t:.2f}", acc, angle, rate, pid, armed])
        t_data.append(t)
        acc_data.append(acc if acc is not None else float("nan"))
        angle_data.append(angle)
        rate_data.append(rate if rate is not None else float("nan"))
        pid_data.append(pid if pid is not None else float("nan"))

    if count == 0 and not warned and time.time() - start > 3:
        print("No data lines recognised after 3 s. Check the RAW lines above,")
        print("or if there are none: module RX -> PC4, GND -> GND, then press reset.")
        warned = True

    t = list(t_data)

    ax1.clear()
    ax1.plot(t, list(acc_data), color="tab:orange", alpha=0.4, label="Accel angle")
    ax1.plot(t, list(angle_data), color="tab:green", linewidth=2, label="Filtered angle")
    ax1.set_ylabel("Angle (deg)")
    ax1.set_title("Balance loop")
    ax1.legend(loc="upper right")
    ax1.grid(True, alpha=0.3)

    ax2.clear()
    ax2.plot(t, list(rate_data), color="tab:blue", label="Gyro rate (D term input)")
    ax2.set_ylabel("Rate (deg/s)")
    ax2.legend(loc="upper right")
    ax2.grid(True, alpha=0.3)

    ax3.clear()
    ax3.plot(t, list(pid_data), color="tab:red", label="PID output")
    ax3.axhline(100, color="k", linestyle="--", linewidth=0.8)
    ax3.axhline(-100, color="k", linestyle="--", linewidth=0.8)
    ax3.axhline(0, color="k", linewidth=0.5)
    ax3.set_ylim(-110, 110)
    ax3.set_ylabel("Output (%)")
    ax3.set_xlabel("Time (s)")
    ax3.legend(loc="upper right")
    ax3.grid(True, alpha=0.3)


ani = animation.FuncAnimation(fig, update, interval=50, cache_frame_data=False)
plt.tight_layout()
plt.show()

log_file.close()
ser.close()
print(f"Saved {log_name} ({count} samples)")