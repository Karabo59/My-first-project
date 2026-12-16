"""One-command live demo: standard PID, then adaptive Smith predictor, both at 300 ms delay.

Put this file in the operator folder (next to control_robot.py), then run:
    python demo_run.py --ip 172.20.10.3
Robot on its stand, wheels off the ground, PC and robot on the same hotspot.
It never touches data\\hw_results.txt (it only runs single runs).
"""
import argparse, os, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, "..", "docs", "figures")
CTRL = os.path.join(HERE, "control_robot.py")

ap = argparse.ArgumentParser()
ap.add_argument("--ip", required=True)
ap.add_argument("--delay-ms", type=float, default=300.0)
ap.add_argument("--duration", type=float, default=12.0)
a = ap.parse_args()


def run(mode, tag):
    cmd = [sys.executable, CTRL, "--ip", a.ip, "--mode", mode, "--rtt-ms", str(a.delay_ms),
           "--wheel", "left", "--duration", str(a.duration), "--tag", tag]
    code = subprocess.call(cmd)
    png = os.path.join(FIG, f"hw_{tag}.png")
    if code == 0 and os.path.exists(png):
        try:
            os.startfile(png)          # opens the figure on Windows
        except Exception:
            print("Figure saved:", png)
    return code


print(f"\nDEMO: {a.delay_ms:.0f} ms network delay, same robot, same setpoints (110 then 130 RPM)\n")
input("Step 1 of 2. Press Enter to run the STANDARD PID ...")
if run("pid", "demo_pid") != 0:
    sys.exit("Run failed. Check the hotspot and the robot, then try again.")
input("\nStep 2 of 2. Press Enter to run the ADAPTIVE SMITH PREDICTOR ...")
if run("smith-adaptive", "demo_smith") != 0:
    sys.exit("Run failed. Check the hotspot and the robot, then try again.")
print("\nDone. Compare the two figures: PID swings, Smith holds the setpoint.")
