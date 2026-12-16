"""
Start the step test on the ESP32 and save the logged data to a CSV file.

Before running:
  - Upload firmware/step_test/step_test.ino to the ESP32
  - CLOSE the Arduino Serial Monitor (only one program can use COM3 at a time)
  - Put the robot's wheels OFF THE GROUND and insert the 18650 cells
  - pip install pyserial        (once, with the venv active)

Run:
    python capture_step.py                 (uses COM3)
    python capture_step.py --port COM5     (if your port is different)
"""

import argparse
import os
import time

import serial

here = os.path.dirname(os.path.abspath(__file__))
default_out = os.path.join(here, "..", "data", "step_test.csv")

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="COM3")
ap.add_argument("--out", default=default_out)
args = ap.parse_args()

os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

ser = serial.Serial(args.port, 115200, timeout=1)
print(f"Opened {args.port}. Waiting for the board to reset...")
time.sleep(2.5)                       # the ESP32 resets when the port opens
ser.reset_input_buffer()

print("Starting test - the wheels will spin for about 15 seconds.")
ser.write(b"g")

rows = []
t_start = time.time()
while True:
    line = ser.readline().decode(errors="ignore").strip()
    if line == "DONE":
        break
    if line and (line.startswith("t_ms") or line[0].isdigit()):
        rows.append(line)
    if time.time() - t_start > 40:
        raise TimeoutError("No DONE message received - check the cells, wiring and port.")
ser.close()

with open(args.out, "w") as f:
    f.write("\n".join(rows) + "\n")
print(f"Saved {len(rows) - 1} samples to {os.path.abspath(args.out)}")
