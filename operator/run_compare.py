"""
Compare the baseline PID with the Smith predictor (fixed-delay and adaptive).

All controllers use the SAME PI gains (kp=0.0036, ki=0.145), so any difference is
caused by the compensation alone.

Produces (in ../docs/figures):
  fig3_compare_fixed_delay.png     baseline vs adaptive Smith at 100/200/300 ms
  fig4_compare_varying_delay.png   drifting delay, with the estimator tracking it
  fig5_compare_measured_trace.png  replay of the real hotspot measurements
  comparison_results.txt           every number, in tables

Run from the operator/ folder:   python run_compare.py
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import sim_core as sc

KP, KI, T_END = 0.0036, 0.145, 12.0
N = int(round(T_END / sc.DT))
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs", "figures")
os.makedirs(OUT, exist_ok=True)

RED, ORANGE, BLUE = "#C0392B", "#D68910", "#1F618D"
PID = lambda: sc.PID(KP, KI)
FIXED = lambda d: (lambda: sc.SmithPredictor(KP, KI, d_init=d, adaptive=False))
ADAPT = lambda: sc.SmithPredictor(KP, KI, alpha=0.2)
# A fair second baseline: a PI detuned (lower gains) so it stays stable up to 300 ms of delay
CAUT = lambda: sc.PID(0.00086, 0.0214)

lines = []
def out(s=""):
    print(s); lines.append(s)

def run(mk, c, f, loss=0.0, seed=5):
    return sc.simulate(mk(), c, f, t_end=T_END, drop_rate=loss, seed=seed)

def fmt(m):
    st = "never" if m["settling_s"] is None else m["settling_s"]
    return f"overshoot {m['overshoot_%']:>5}%  settling {str(st):>5} s  off-target {m['time_off_target_%']:>5}%  IAE {m['IAE']:>6}"

# ---------------- 1. fixed delays ----------------
out("1) FIXED ROUND-TRIP DELAY - baseline PID, cautious PID and adaptive Smith predictor")
fixed_res = {}
for ms in [0, 50, 100, 200, 300, 500]:
    d = sc.constant_delay(N, ms / 2000.0)
    b, a, c = run(PID, d, d), run(ADAPT, d, d), run(CAUT, d, d)
    fixed_res[ms] = (b, a)
    out(f"  RTT {ms:>3} ms | PID   : {fmt(sc.metrics(b))}")
    out(f"             | Caut. : {fmt(sc.metrics(c))}")
    out(f"             | Smith : {fmt(sc.metrics(a))}   (estimated delay {a.d_est[-1]*1000:.0f} ms)")
out("  Note: the estimate is the delay the loop really experiences, which includes the")
out("  20 ms sampling step, so it reads a little above the nominal network delay.\n")

fig, axes = plt.subplots(3, 1, figsize=(7, 7), sharex=True)
for ax, ms in zip(axes, [100, 200, 300]):
    b, a = fixed_res[ms]
    ax.plot(b.t, b.setpoint, "k--", lw=1, label="Setpoint")
    ax.plot(b.t, b.output, color=RED, lw=1.4, label="Baseline PID")
    ax.plot(a.t, a.output, color=BLUE, lw=1.8, label="Adaptive Smith predictor")
    ax.set_ylim(-40, 170); ax.set_ylabel("RPM"); ax.grid(alpha=0.3)
    ax.set_title(f"Round-trip delay {ms} ms", fontsize=10, loc="left")
axes[0].legend(loc="upper right", fontsize=8); axes[-1].set_xlabel("Time (s)")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig3_compare_fixed_delay.png"), dpi=160); plt.close(fig)

# ---------------- 2. drifting delay ----------------
cmd = sc.varying_delay(N, sc.DT, 0.10, 0.07, 0.015, 6.0, seed=1)
fb = sc.varying_delay(N, sc.DT, 0.10, 0.07, 0.015, 6.0, seed=2)
out("2) DRIFTING DELAY (about 60-340 ms) with 2% packet loss")
drift = {"Baseline PID": run(PID, cmd, fb, 0.02), "Cautious PID": run(CAUT, cmd, fb, 0.02), "Smith, fixed 100 ms": run(FIXED(0.10), cmd, fb, 0.02),
         "Smith, fixed 200 ms": run(FIXED(0.20), cmd, fb, 0.02), "Smith, fixed 300 ms": run(FIXED(0.30), cmd, fb, 0.02),
         "Adaptive Smith": run(ADAPT, cmd, fb, 0.02)}
for k, r in drift.items():
    out(f"  {k:<22}: {fmt(sc.metrics(r))}")
out()
fig, (a1, a2) = plt.subplots(2, 1, figsize=(7, 5.5), sharex=True, gridspec_kw={"height_ratios": [1, 1.8]})
ad = drift["Adaptive Smith"]
a1.plot(ad.t, ad.rtt * 1000, color="#B7950B", lw=1, label="True round-trip delay")
a1.plot(ad.t, ad.d_est * 1000, color=BLUE, lw=1.6, label="Estimated by the controller")
a1.set_ylabel("Delay (ms)"); a1.grid(alpha=0.3); a1.legend(fontsize=8, loc="upper right")
a2.plot(ad.t, ad.setpoint, "k--", lw=1, label="Setpoint")
a2.plot(ad.t, drift["Baseline PID"].output, color=RED, lw=1.3, label="Baseline PID")
a2.plot(ad.t, drift["Smith, fixed 100 ms"].output, color=ORANGE, lw=1.2, ls=":", label="Smith, fixed 100 ms assumed")
a2.plot(ad.t, ad.output, color=BLUE, lw=1.8, label="Adaptive Smith predictor")
a2.set_ylim(-60, 170); a2.set_ylabel("RPM"); a2.set_xlabel("Time (s)"); a2.grid(alpha=0.3); a2.legend(fontsize=8, loc="lower right")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig4_compare_varying_delay.png"), dpi=160); plt.close(fig)

# ---------------- 3. measured hotspot trace ----------------
tr = sc.trace_delay(N, sc.DT)
out("3) REPLAY OF THE MEASURED HOTSPOT TRACE (59-800 ms), original order")
mt = {"Baseline PID": run(PID, tr, tr), "Cautious PID": run(CAUT, tr, tr), "Smith, fixed 200 ms": run(FIXED(0.20), tr, tr),
      "Smith, fixed 300 ms": run(FIXED(0.30), tr, tr), "Adaptive Smith": run(ADAPT, tr, tr)}
for k, r in mt.items():
    out(f"  {k:<22}: {fmt(sc.metrics(r))}")
out()
fig, (a1, a2) = plt.subplots(2, 1, figsize=(7, 5.5), sharex=True, gridspec_kw={"height_ratios": [1, 1.8]})
ad = mt["Adaptive Smith"]
a1.plot(ad.t, ad.rtt * 1000, color="#B7950B", lw=1.2, label="Measured delay (replayed)")
a1.plot(ad.t, ad.d_est * 1000, color=BLUE, lw=1.6, label="Estimated by the controller")
a1.set_ylabel("Delay (ms)"); a1.grid(alpha=0.3); a1.legend(fontsize=8, loc="upper right")
a2.plot(ad.t, ad.setpoint, "k--", lw=1, label="Setpoint")
a2.plot(ad.t, mt["Baseline PID"].output, color=RED, lw=1.3, label="Baseline PID")
a2.plot(ad.t, mt["Smith, fixed 200 ms"].output, color=ORANGE, lw=1.2, ls=":", label="Smith, fixed 200 ms assumed")
a2.plot(ad.t, ad.output, color=BLUE, lw=1.8, label="Adaptive Smith predictor")
a2.set_ylim(-60, 170); a2.set_ylabel("RPM"); a2.set_xlabel("Time (s)"); a2.grid(alpha=0.3); a2.legend(fontsize=8, loc="lower right")
fig.tight_layout(); fig.savefig(os.path.join(OUT, "fig5_compare_measured_trace.png"), dpi=160); plt.close(fig)

# ---------------- 4. held-out: shuffled measured sequences ----------------
rng = np.random.default_rng(42)
seqs = [list(sc.HOTSPOT_RTT_MS)] + [list(rng.permutation(sc.HOTSPOT_RTT_MS)) for _ in range(10)]
traces = [sc.trace_delay(N, sc.DT, rtt_ms=s) for s in seqs]
out("4) HELD-OUT TEST: measured trace in original order + 10 shuffled orders (11 runs)")
out(f"  {'controller':<24}{'overshoot mean (max)':<24}{'off-target mean (max)':<25}{'IAE mean':<10}settles")
for name, mk in [("Baseline PID", PID), ("Cautious PID", CAUT), ("Smith, fixed 100 ms", FIXED(0.10)), ("Smith, fixed 200 ms", FIXED(0.20)),
                 ("Smith, fixed 300 ms", FIXED(0.30)), ("Adaptive Smith", ADAPT)]:
    ms = [sc.metrics(run(mk, t, t)) for t in traces]
    o = [m["overshoot_%"] for m in ms]; f = [m["time_off_target_%"] for m in ms]; i = [m["IAE"] for m in ms]
    ok = sum(m["settling_s"] is not None for m in ms)
    out(f"  {name:<24}{np.mean(o):>5.1f}% ({max(o):>5.1f}%){'':<8}{np.mean(f):>5.1f}% ({max(f):>5.1f}%){'':<9}{np.mean(i):>6.1f}    {ok}/11")
out()

# ---------------- 5. robustness to a wrong motor model ----------------
out("5) ROBUSTNESS: Smith predictor whose model is WRONG (true motor: gain 175, tau 0.07 s; nominal model: gain 160, tau 0.04 s)")
out("   model error = (gain multiplier, time-constant multiplier); adaptive delay estimation on")
out(f"   {'model error':<14}{'fixed RTT 200 ms: ovs / settle / off%':<42}{'drifting delay: ovs / off%'}")
d200 = sc.constant_delay(N, 0.10)
for g, s in [(1.0, 1.0), (0.7, 1.0), (1.3, 1.0), (1.0, 0.5), (1.0, 1.5), (0.7, 1.5), (1.3, 0.5)]:
    mk = lambda: sc.SmithPredictor(KP, KI, model=sc.MotorPlant(160 * g, 0.04 * s), alpha=0.2)
    m1 = sc.metrics(run(mk, d200, d200)); m2 = sc.metrics(run(mk, cmd, fb, 0.02))
    st = "never" if m1["settling_s"] is None else m1["settling_s"]
    out(f"   {str((g, s)):<14}{m1['overshoot_%']:>5}% / {str(st):>5} s / {m1['time_off_target_%']:>5}%{'':<12}{m2['overshoot_%']:>5}% / {m2['time_off_target_%']:>5}%")
out()
out("Baseline PID for reference: fixed 200 ms -> " + fmt(sc.metrics(fixed_res[200][0])))

with open(os.path.join(OUT, "comparison_results.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")
print("\nSaved figures and comparison_results.txt to", os.path.abspath(OUT))
