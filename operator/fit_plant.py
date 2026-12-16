"""
Fit the real motor's gain and time constant from the step-test data.

Model (same shape the simulator uses, plus a small start-up lag):
    speed(t) = K_ss * (1 - exp(-(t - t0) / tau))    for t > t0

We fit the CUMULATIVE pulse count, not the speed, because a speed sensor
with ~20 slots gives only a few pulses per 50 ms - differentiating that is
too noisy. Integrating the model gives the count curve:
    count(t) = (slots/60) * K_ss * [ (t-t0) - tau * (1 - exp(-(t-t0)/tau)) ]

Run:
    python fit_plant.py --slots 20
    python fit_plant.py --slots 20 --csv ../data/step_test.csv
"""

import argparse
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit

here = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument("--slots", type=int, required=True, help="number of slots on the encoder disc")
ap.add_argument("--csv", default=os.path.join(here, "..", "data", "step_test.csv"))
ap.add_argument("--out", default=os.path.join(here, "..", "docs", "figures", "step_test_fit.png"))
args = ap.parse_args()
SLOTS = args.slots


def count_model(t, k_ss, tau, t0):
    ts = np.clip(t - t0, 0.0, None)
    return (SLOTS / 60.0) * k_ss * (ts - tau * (1.0 - np.exp(-ts / tau)))


data = np.genfromtxt(args.csv, delimiter=",", names=True)
t_ms, duty = data["t_ms"], data["duty"]
counts = {"left": data["left"], "right": data["right"]}

# find each step: duty goes from 0 to >0, then back to 0
starts = [i for i in range(1, len(duty)) if duty[i] > 0 and duty[i - 1] == 0]
steps = []
for s in starts:
    e = s
    while e < len(duty) and duty[e] == duty[s]:
        e += 1
    steps.append((s, e, duty[s] / 255.0))          # u = duty as a fraction

results = {"left": [], "right": []}                  # (u, k_ss, tau, t0)
fig, axes = plt.subplots(2, len(steps), figsize=(4.2 * len(steps), 6), squeeze=False)

for row, side in enumerate(["left", "right"]):
    c = counts[side]
    for col, (s, e, u) in enumerate(steps):
        t = (t_ms[s:e] - t_ms[s]) / 1000.0
        y = c[s:e] - c[s]
        ax = axes[row][col]

        # is the wheel actually moving at the end of the step?
        tail = t > t[-1] - 0.5
        end_rate = (y[-1] - y[tail][0]) / 0.5                 # pulses per second
        end_rpm = end_rate * 60.0 / SLOTS

        # smoothed speed for the plot only (150 ms window)
        w = 15
        rpm = np.full_like(y, np.nan, dtype=float)
        rpm[w:] = (y[w:] - y[:-w]) / (w * 0.01) * 60.0 / SLOTS
        ax.plot(t, rpm, color="#999999", lw=1, label="measured (150 ms avg)")

        if end_rpm < 5.0:
            ax.set_title(f"{side}, u={u:.2f}: NOT MOVING", fontsize=9, color="#C0392B")
            ax.set_ylim(0, 200); ax.grid(alpha=0.3)
            continue

        p0 = [end_rpm, 0.15, 0.03]
        try:
            popt, _ = curve_fit(count_model, t, y, p0=p0,
                                bounds=([0, 0.01, 0.0], [600, 2.0, 0.5]))
        except RuntimeError:
            ax.set_title(f"{side}, u={u:.2f}: fit failed", fontsize=9, color="#C0392B")
            continue
        k_ss, tau, t0 = popt
        results[side].append((u, k_ss, tau, t0))

        tt = np.linspace(0, t[-1], 300)
        speed_fit = np.where(tt > t0, k_ss * (1 - np.exp(-(tt - t0) / tau)), 0.0)
        ax.plot(tt, speed_fit, color="#C0392B", lw=1.8, label="fitted model")
        ax.set_title(f"{side}, u={u:.2f}: {k_ss:.0f} RPM, tau={tau:.2f}s", fontsize=9)
        ax.set_ylim(0, max(200, k_ss * 1.3)); ax.grid(alpha=0.3)
    axes[row][0].set_ylabel("Wheel speed (RPM)")
for col in range(len(steps)):
    axes[1][col].set_xlabel("Time since step (s)")
axes[0][0].legend(fontsize=7, loc="lower right")
fig.suptitle("Real motor step response vs fitted first-order model", weight="bold")
fig.tight_layout(rect=[0, 0, 1, 0.96])
os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
fig.savefig(args.out, dpi=150)
print("Saved plot:", os.path.abspath(args.out), "\n")

# ---- results table + suggested simulator numbers ----
all_k, all_tau, all_t0, all_u, all_kss = [], [], [], [], []
for side in ["left", "right"]:
    print(f"{side.upper()} motor")
    print("  duty u   steady speed   gain (RPM/u)   tau (s)   start lag (s)")
    for u, k_ss, tau, t0 in results[side]:
        print(f"  {u:5.2f}   {k_ss:8.1f} RPM   {k_ss / u:9.1f}   {tau:7.3f}   {t0:9.3f}")
        all_u.append(u); all_kss.append(k_ss); all_tau.append(tau); all_t0.append(t0)
    print()

if len(all_u) == 0:
    print("No usable steps - the wheels did not turn. Check power, or raise the test duties.")
else:
    print("Combined over all moving steps:")
    print(f"  mean tau        : {np.mean(all_tau):.3f} s")
    print(f"  mean start lag  : {np.mean(all_t0):.3f} s")
    if len(set(np.round(all_u, 3))) >= 2:
        slope, intercept = np.polyfit(all_u, all_kss, 1)
        dead = -intercept / slope
        print(f"  gain (slope)    : {slope:.1f} RPM per unit duty")
        print(f"  dead zone (u0)  : {dead:.2f}  (below this duty the motor barely moves)")
        gain = slope
        dead_zone = max(0.0, dead)
    else:
        gain = float(np.mean(np.array(all_kss) / np.array(all_u)))
        dead_zone = 0.0
        print(f"  gain            : {gain:.1f} RPM per unit duty (only one duty moved)")
    print("\nSuggested simulator plant (paste into sim_core.py / run_baseline.py):")
    print(f"  MotorPlant(gain={gain:.0f}, tau={np.mean(all_tau):.2f}, u_limit=0.8, dead_zone={dead_zone:.2f})")
