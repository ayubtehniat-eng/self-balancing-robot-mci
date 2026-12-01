#!/bin/bash
# Lab 11 Task 1: free the serial port, fix its permissions, and run plot.py
# Usage:  ./run_plot.sh              (Task 1 angle plot)
#         ./run_plot.sh plot_pid.py  (balance loop + CSV log)

# Pick the serial port automatically:
#   V2.1 board -> built-in ST-LINK serial port, /dev/ttyACM0 (no module)
#   V2 board   -> USB-serial module on PC4/PC5, /dev/ttyUSB0
if [ -e /dev/ttyACM0 ]; then
    PORT="/dev/ttyACM0"
elif [ -e /dev/ttyUSB0 ]; then
    PORT="/dev/ttyUSB0"
else
    echo "No serial port found. Is the board (or the USB module) plugged in?"
    ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
    exit 1
fi
echo "Using $PORT"
export PORT

# Go to the folder this script is in, so .venv and the plot script are found
cd "$(dirname "$0")" || exit 1

# Kill any process holding the serial port (e.g. screen sessions)
echo "Checking for processes on $PORT..."
sudo fuser -k "$PORT" 2>/dev/null && echo "Killed blocking process(es)" && sleep 1

# Fix permissions
echo "Setting permissions on $PORT..."
sudo chmod 666 "$PORT"

# Create the venv the first time, then activate it
if [ ! -d .venv ]; then
    echo "Creating .venv and installing packages..."
    python3 -m venv .venv
    source .venv/bin/activate
    pip install pyserial matplotlib
else
    source .venv/bin/activate
fi

# Run the plot
echo "Starting ${1:-plot.py}..."
python3 "${1:-plot.py}"
