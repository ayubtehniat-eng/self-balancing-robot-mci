#!/usr/bin/env python3
"""Live plot of everything the robot sends, plus a CSV log for the report.

    python3 plot_pid.py                        (finds the USB-serial adapter)
    SERIAL_PORT=/dev/cu.usbserial-0001 python3 plot_pid.py

Panels (left, over time):
    1. Angle      filtered angle, accelerometer angle, setpoint, bal (average)
    2. Gyro rate  the D term's input
    3. Output     PID output to the motors (%), with the +/-100 % limits
    4. Line       line position (-1 = under S1 .. +1 = under S8) and the turn
                  command (%); green background while line following is on
Panels (right, live):
    QTR-8A        the 8 sensor readings as bars, black/white by the threshold
    Steering      where it is turning right now

Close only one program on the port at a time: stop the dashboard
(tune_plot.py) before running this, they cannot share the serial port.
Needs: python3 -m pip install pyserial matplotlib
"""
import csv
import glob
import os
import re
import sys
import time
from collections import deque

import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.gridspec import GridSpec

BAUD = 115200
WINDOW_S = 15.0                    # seconds of history on screen
HERE = os.path.dirname(os.path.abspath(__file__))
PAIR = re.compile(r"(\w+)=\s*(-?[\d.]+)")


def find_port():
    if os.environ.get("SERIAL_PORT"):
        return os.environ["SERIAL_PORT"]
    for pattern in ("/dev/cu.usbserial*", "/dev/cu.wchusbserial*", "/dev/cu.SLAB*",
                    "/dev/ttyUSB*", "/dev/ttyACM*", "/dev/cu.usbmodem*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return None


def config_value(name, default):
    """Read a #define from Core/Inc/config.h so the plot matches the firmware."""
    try:
        with open(os.path.join(HERE, "Core", "Inc", "config.h")) as f:
            for line in f:
                m = re.match(r"\s*#define\s+%s\s+(-?[\d.]+)" % name, line)
                if m:
                    return float(m.group(1))
    except OSError:
        pass
    return default


BLACK_FROM = config_value("QTR_BLACK_FROM", 3940)
TURN_MAX = config_value("LINE_TURN_MAX", 60)

port = find_port()
if port is None:
    sys.exit("No USB-serial adapter found. Plug it in (and close the dashboard).")
try:
    ser = serial.Serial(port, BAUD, timeout=0)
except serial.SerialException as e:
    sys.exit(f"Cannot open {port}: {e}\nIs the dashboard (tune_plot.py) or screen still running?")
print(f"Reading {port} at {BAUD} baud | QTR black from {BLACK_FROM:.0f}, turn max {TURN_MAX:.0f}%")

log_name = time.strftime("robot_log_%Y%m%d_%H%M%S.csv")
log_file = open(log_name, "w", newline="")
FIELDS = ["t_s", "filt", "acc", "rate", "pid", "sp", "bal", "arm", "kp", "kd",
          "lf", "lp", "nb", "turn"] + [f"q{i}" for i in range(1, 9)]
log = csv.writer(log_file)
log.writerow(FIELDS)
print(f"Logging to {log_name}  (close the plot window to stop)")

hist = {k: deque() for k in ("t", "filt", "acc", "rate", "pid", "sp", "bal",
                             "lf", "lp", "turn")}
latest = {"q": [float("nan")] * 8, "lf": 0.0, "lp": 0.0, "nb": 0.0, "turn": 0.0,
          "kp": float("nan"), "kd": float("nan"), "arm": 0.0}
t0 = time.monotonic()
buf = b""
n_balance = 0
raw_shown = 0
start = time.monotonic()
warned = False


def handle(text):
    """One line from the robot."""
    global n_balance
    vals = {k.lower(): float(v) for k, v in PAIR.findall(text)}
    t = time.monotonic() - t0
    if "q1" in vals and "q8" in vals:                      # QTR line
        latest["q"] = [vals[f"q{i}"] for i in range(1, 9)]
        return
    if "lf" in vals and "lp" in vals:                      # line-follow status
        for k in ("lf", "lp", "nb", "turn"):
            latest[k] = vals.get(k, latest[k])
        return
    if "filt" not in vals:                                 # start-up text etc.
        return
    n_balance += 1                                         # balance line
    latest["kp"] = vals.get("kp", latest["kp"])
    latest["kd"] = vals.get("kd", latest["kd"])
    latest["arm"] = vals.get("arm", latest["arm"])
    row = {"t": t, "filt": vals["filt"], "acc": vals.get("acc", float("nan")),
           "rate": vals.get("rate", float("nan")), "pid": vals.get("pid", float("nan")),
           "sp": vals.get("sp", float("nan")), "bal": vals.get("bal", float("nan")),
           "lf": latest["lf"], "lp": latest["lp"], "turn": latest["turn"]}
    for k, v in row.items():
        hist[k].append(v)
    while hist["t"] and hist["t"][0] < t - WINDOW_S:
        for d in hist.values():
            d.popleft()
    log.writerow([f"{t:.3f}", row["filt"], row["acc"], row["rate"], row["pid"],
                  row["sp"], row["bal"], latest["arm"], latest["kp"], latest["kd"],
                  latest["lf"], latest["lp"], latest["nb"], latest["turn"]]
                 + latest["q"])


fig = plt.figure(figsize=(14, 9))
fig.canvas.manager.set_window_title("Self-balancing robot: live")
gs = GridSpec(4, 3, figure=fig, width_ratios=[2.2, 2.2, 1.4], hspace=0.35, wspace=0.35)
ax_ang = fig.add_subplot(gs[0, :2])
ax_rate = fig.add_subplot(gs[1, :2], sharex=ax_ang)
ax_pid = fig.add_subplot(gs[2, :2], sharex=ax_ang)
ax_line = fig.add_subplot(gs[3, :2], sharex=ax_ang)
ax_qtr = fig.add_subplot(gs[0:2, 2])
ax_steer = fig.add_subplot(gs[2:4, 2])


def update(_frame):
    global buf, raw_shown, warned
    try:
        buf += ser.read(4096)
    except serial.SerialException as e:
        print("Serial port lost:", e)
        plt.close(fig)
        return
    while b"\n" in buf:
        raw, buf = buf.split(b"\n", 1)
        text = raw.decode("latin1").strip()
        if not text:
            continue
        if raw_shown < 5:
            print("RAW:", text[:120])
            raw_shown += 1
        handle(text)

    if n_balance == 0 and not warned and time.monotonic() - start > 3:
        print("No balance lines after 3 s. Check the RAW lines above; if there are none:")
        print("adapter RX -> PC4, TX -> PC5, GND -> GND, and press the board's reset.")
        warned = True

    t = list(hist["t"])

    ax_ang.clear()
    ax_ang.plot(t, list(hist["acc"]), color="tab:orange", alpha=0.35, lw=1, label="accel angle")
    ax_ang.plot(t, list(hist["filt"]), color="tab:blue", lw=2, label="filtered angle")
    ax_ang.plot(t, list(hist["sp"]), color="tab:red", lw=1.5, ls="--", label="setpoint")
    ax_ang.plot(t, list(hist["bal"]), color="tab:green", lw=1.2, label="bal (average)")
    ax_ang.set_ylabel("angle (deg)")
    kp, kd = latest["kp"], latest["kd"]
    ax_ang.set_title(f"Balance   Kp {kp:.2f}  Kd {kd:.3f}   {'ARMED' if latest['arm'] else 'motors off'}",
                     loc="left", fontsize=10)
    ax_ang.legend(loc="upper right", fontsize=8, ncol=4)
    ax_ang.grid(True, alpha=0.3)

    ax_rate.clear()
    ax_rate.plot(t, list(hist["rate"]), color="tab:purple", lw=1, label="gyro rate (D-term input)")
    ax_rate.axhline(0, color="k", lw=0.5)
    ax_rate.set_ylabel("rate (deg/s)")
    ax_rate.legend(loc="upper right", fontsize=8)
    ax_rate.grid(True, alpha=0.3)

    ax_pid.clear()
    ax_pid.plot(t, list(hist["pid"]), color="tab:red", lw=1, label="PID output to motors")
    for y in (100, -100):
        ax_pid.axhline(y, color="k", ls="--", lw=0.8)
    ax_pid.axhline(0, color="k", lw=0.5)
    ax_pid.set_ylim(-110, 110)
    ax_pid.set_ylabel("output (%)")
    ax_pid.legend(loc="upper right", fontsize=8)
    ax_pid.grid(True, alpha=0.3)

    ax_line.clear()
    lf = list(hist["lf"])
    if t:
        ax_line.fill_between(t, -1.1, 1.1, where=[v > 0.5 for v in lf], color="tab:green",
                             alpha=0.12, step="post", label="following")
    ax_line.plot(t, list(hist["lp"]), color="k", lw=1.5, label="line position (-1 S1 .. +1 S8)")
    ax_line.axhline(0, color="k", lw=0.5)
    ax_line.set_ylim(-1.1, 1.1)
    ax_line.set_ylabel("line position")
    ax_line.set_xlabel("time (s)")
    ax_line.grid(True, alpha=0.3)
    ax_turn = ax_line.twinx() if not hasattr(ax_line, "_twin") else ax_line._twin
    ax_line._twin = ax_turn
    ax_turn.clear()
    ax_turn.plot(t, list(hist["turn"]), color="tab:cyan", lw=1.2, label="turn command (%)")
    ax_turn.set_ylim(-TURN_MAX * 1.1, TURN_MAX * 1.1)
    ax_turn.set_ylabel("turn (%)  + = right", color="tab:cyan")
    h1, l1 = ax_line.get_legend_handles_labels()
    h2, l2 = ax_turn.get_legend_handles_labels()
    ax_line.legend(h1 + h2, l1 + l2, loc="upper right", fontsize=8, ncol=3)

    ax_qtr.clear()
    q = latest["q"]
    colors = ["#222222" if v >= BLACK_FROM else "#e8e6df" for v in q]
    ax_qtr.bar(range(1, 9), q, color=colors, edgecolor="#888888")
    ax_qtr.axhline(BLACK_FROM, color="tab:red", ls="--", lw=1)
    lo = min([v for v in q if v == v] + [BLACK_FROM]) - 100
    ax_qtr.set_ylim(max(0, lo), 4100)
    ax_qtr.set_xticks(range(1, 9))
    ax_qtr.set_xticklabels([f"S{i}" for i in range(1, 9)], fontsize=8)
    ax_qtr.set_title(f"QTR-8A  (black from {BLACK_FROM:.0f}, red line)", fontsize=10)
    ax_qtr.grid(True, axis="y", alpha=0.3)

    ax_steer.clear()
    turn, lp, nb = latest["turn"], latest["lp"], latest["nb"]
    seen = 0 < nb < 8
    ax_steer.set_xlim(-TURN_MAX, TURN_MAX)
    ax_steer.set_ylim(0, 1)
    ax_steer.axvline(0, color="k", lw=0.8)
    # turn > 0 = RIGHT (line on the S8/right side -> + position -> + turn, and
    # the robot follows the line), so the bar points the way it turns
    ax_steer.barh(0.55, turn, height=0.25, color="tab:cyan" if seen else "#cccccc")
    ax_steer.plot([lp * TURN_MAX], [0.2], marker="v", ms=14, color="k" if seen else "#bbbbbb")
    ax_steer.text(0, 0.88, "FOLLOWING" if latest["lf"] else "not following (blue button starts)",
                  ha="center", fontsize=10, color="tab:green" if latest["lf"] else "gray")
    if seen:
        way = "RIGHT" if turn > 0.5 else "LEFT" if turn < -0.5 else "straight"
        ax_steer.text(0, 0.75, f"turning {way}  {abs(turn):.0f}%", ha="center", fontsize=12, weight="bold")
    else:
        ax_steer.text(0, 0.75, "no line" + (" (all black: lifted?)" if nb >= 8 else ""),
                      ha="center", fontsize=12, weight="bold", color="gray")
    ax_steer.set_yticks([])
    ax_steer.set_xticks([-TURN_MAX, 0, TURN_MAX])
    ax_steer.set_xticklabels(["LEFT", "0", "RIGHT"])
    ax_steer.set_title("Steering  (bar = turn, ▼ = where the line is)", fontsize=10)


ani = animation.FuncAnimation(fig, update, interval=100, cache_frame_data=False)
try:
    plt.show()
finally:
    log_file.close()
    ser.close()
    print(f"Saved {log_name} ({n_balance} balance samples)")
