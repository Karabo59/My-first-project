"""
Baseline experiment: a plain PID, tuned for ZERO delay, controlling the
simulated motor over a delayed network link.

This produces the evidence of "the problem" for the project:
  Figure 1 - step response at increasing fixed round-trip delay
  Figure 2 - response under realistic, time-varying delay
  Printed table + docs/figures/baseline_metrics.txt - the numbers

Run from the operator/ folder with the venv active:
    python run_baseline.py
"""

import os
import numpy as np
import matplotlib
matplotlib.use("Agg")          # save figures to files (no pop-up windows needed)
import matplotlib.pyplot as plt

from sim_core import (DT, PID, constant_delay, varying_delay, simulate, metrics)

KP, KI = 0.0036, 0.145         # tuned for good response with NO delay (measured motor)
T_END = 12.0
N = int(round(T_END / DT))
OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "figures")
os.makedirs(OUT_DIR, exist_ok=True)


def run_fixed(rtt_s: float):
    d = constant_delay(N, rtt_s / 2.0)                 # split evenly: command + feedback
    return simulate(PID(KP, KI), d, d, t_end=T_END)


# ---------------- Experiment 1: fixed round-trip delay sweep ----------------
rtts_ms = [0, 50, 100, 200, 300]
results = {ms: run_fixed(ms / 1000.0) for ms in rtts_ms}

fig, axes = plt.subplots(len(rtts_ms), 1, figsize=(9, 10), sharex=True)
for ax, ms in zip(axes, rtts_ms):
    res = results[ms]
    ax.plot(res.t, res.setpoint, "k--", lw=1, label="Setpoint")
    ax.plot(res.t, res.output, color="#C0392B" if ms >= 200 else "#1F618D", lw=1.6, label="Wheel speed")
    ax.set_ylabel("RPM")
    ax.set_ylim(-40, 170)
    m = metrics(res)
    ax.set_title(f"Round-trip delay {ms} ms   |   overshoot {m['overshoot_%']}%   "
                 f"off target {m['time_off_target_%']}% of the time", fontsize=10, loc="left")
    ax.grid(alpha=0.3)
axes[0].legend(loc="upper right", fontsize=8)
axes[-1].set_xlabel("Time (s)")
fig.suptitle("Baseline PID (tuned for no delay) under increasing network delay", fontsize=12, weight="bold")
fig.tight_layout(rect=[0, 0, 1, 0.97])
fig.savefig(os.path.join(OUT_DIR, "fig1_baseline_fixed_delay.png"), dpi=160)
plt.close(fig)

# ---------------- Experiment 2: realistic time-varying delay ----------------
# one-way delay drifts around 100 ms by +/-70 ms with jitter  ->  RTT roughly 60-340 ms
cmd_d = varying_delay(N, DT, mean=0.10, swing=0.07, jitter=0.015, period=6.0, seed=1)
fb_d = varying_delay(N, DT, mean=0.10, swing=0.07, jitter=0.015, period=6.0, seed=2)
res_var = simulate(PID(KP, KI), cmd_d, fb_d, t_end=T_END, drop_rate=0.02, seed=5)

fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True,
                             gridspec_kw={"height_ratios": [1, 2]})
a1.plot(res_var.t, res_var.rtt * 1000, color="#B7950B", lw=1.2)
a1.set_ylabel("Round-trip\ndelay (ms)")
a1.set_title("Time-varying network delay (with 2% packet loss)", fontsize=10, loc="left")
a1.grid(alpha=0.3)
a2.plot(res_var.t, res_var.setpoint, "k--", lw=1, label="Setpoint")
a2.plot(res_var.t, res_var.output, color="#C0392B", lw=1.5, label="Wheel speed (baseline PID)")
a2.set_ylabel("RPM"); a2.set_xlabel("Time (s)")
a2.set_ylim(-40, 170); a2.grid(alpha=0.3); a2.legend(loc="upper right", fontsize=8)
a2.set_title("Baseline PID response", fontsize=10, loc="left")
fig.tight_layout()
fig.savefig(os.path.join(OUT_DIR, "fig2_baseline_varying_delay.png"), dpi=160)
plt.close(fig)

# ---------------- Table of numbers ----------------
lines = ["Baseline PID (kp=%.3f, ki=%.3f). Overshoot/settling are for the first step (0 -> 110 RPM);" % (KP, KI),
         "'Off target' and IAE cover the whole 12 s run.",
         "%-18s %-14s %-14s %-14s %-12s %-8s" % ("Condition", "Overshoot (%)", "Settling (s)", "Off target (%)", "Oscillating", "IAE")]
for ms in rtts_ms:
    m = metrics(results[ms])
    lines.append("%-18s %-14s %-14s %-14s %-12s %-8s" % (
        f"Fixed RTT {ms} ms", m["overshoot_%"],
        "never" if m["settling_s"] is None else m["settling_s"],
        m["time_off_target_%"], "YES" if m["oscillating"] else "no", m["IAE"]))
m = metrics(res_var)
lines.append("%-18s %-14s %-14s %-14s %-12s %-8s" % (
    "Time-varying", m["overshoot_%"], "never" if m["settling_s"] is None else m["settling_s"],
    m["time_off_target_%"], "YES" if m["oscillating"] else "no", m["IAE"]))
text = "\n".join(lines)
print(text)
with open(os.path.join(OUT_DIR, "baseline_metrics.txt"), "w") as f:
    f.write(text + "\n")
print("\nSaved figures + metrics to:", os.path.abspath(OUT_DIR))
