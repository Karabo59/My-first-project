"""
PC side of the delay-robust control loop (runs the controller on the PC and
talks to the ESP32 robot over UDP / WiFi).

It uses the SAME controller classes as the simulation (sim_core.py), so what
you see on the robot can be compared directly with the simulation results.

Because the real WiFi delay is small and uncontrolled, extra network delay is
INJECTED here (in both directions) so the tests are repeatable:
   --rtt-ms 200            constant 200 ms round trip
   --profile drift         delay drifting between about 60 and 340 ms
   --profile trace         replay of the delays measured on the hotspot

Before running:
  - Upload firmware/control_robot/control_robot.ino (set WiFi name/password)
  - Read the robot's IP address from the Serial Monitor, then CLOSE the Serial Monitor
  - PC and robot must be on the same WiFi network
  - Wheels OFF THE GROUND, 18650 cells in

Examples (run from the operator/ folder with the venv active):
  python control_robot.py --ip 192.168.0.45 --mode smith-adaptive --rtt-ms 200
  python control_robot.py --ip 192.168.0.45 --sweep          (the full comparison, ~4 min)

Modes:  pid | cautious | smith-fixed | smith-adaptive
Stop at any time with Ctrl+C (the motors are stopped).
"""
import argparse
import csv
import os
import socket
import struct
import sys
import time
from collections import deque
from types import SimpleNamespace

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import sim_core as sc

# Same controller gains as run_compare.py (tuned for the measured motor)
KP, KI = 0.0036, 0.145
CAUTIOUS = (0.00086, 0.0214)

CMD = struct.Struct("<Ifd")          # seq, duty, t_pc                    = 16 bytes
FB = struct.Struct("<IdfffB")        # seq, echo_t, hold_s, rpm_l, rpm_r, failsafe = 25 bytes
assert CMD.size == 16 and FB.size == 25

HERE = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(HERE, "..", "data")
FIG_DIR = os.path.join(HERE, "..", "docs", "figures")
RED, ORANGE, BLUE, GREY = "#C0392B", "#D68910", "#1F618D", "#7F8C8D"
_seq = [int(time.time()) & 0x0FFFFFFF]       # sequence numbers keep growing across runs


def make_controller(mode, fixed_ms):
    if mode == "pid":
        return sc.PID(KP, KI)
    if mode == "cautious":
        return sc.PID(*CAUTIOUS)
    if mode == "smith-fixed":
        return sc.SmithPredictor(KP, KI, d_init=fixed_ms / 1000.0, adaptive=False)
    if mode == "smith-adaptive":
        return sc.SmithPredictor(KP, KI, alpha=0.2)
    raise ValueError(mode)


def delay_profile(profile, rtt_ms, n):
    """One-way delay (seconds) for every control step."""
    if profile == "const":
        return sc.constant_delay(n, rtt_ms / 2000.0)
    if profile == "drift":
        return sc.varying_delay(n, sc.DT, 0.10, 0.07, 0.015, 6.0, seed=1)
    if profile == "trace":
        return sc.trace_delay(n, sc.DT)
    raise ValueError(profile)


class DelayLine:
    """First-in-first-out delay: items come out after their own delay, in order."""
    def __init__(self):
        self.q = deque()
        self.last = 0.0

    def push(self, now, item, delay):
        rel = max(now + max(0.0, delay), self.last)
        self.last = rel
        self.q.append((rel, item))

    def pop_ready(self, now):
        out = []
        while self.q and self.q[0][0] <= now:
            out.append(self.q.popleft()[1])
        return out


def safe_send(sock, pkt, addr):
    try:
        sock.sendto(pkt, addr)
    except OSError:
        pass          # Windows can report an earlier 'port closed' here; ignore it


def send_cmd(sock, addr, u, t):
    _seq[0] += 1
    safe_send(sock, CMD.pack(_seq[0], float(u), float(t)), addr)


def drain(sock):
    out = []
    while True:
        try:
            data, _ = sock.recvfrom(256)
        except (BlockingIOError, ConnectionResetError):
            return out
        if len(data) == FB.size:
            out.append(FB.unpack(data))


def stop_robot(sock, addr):
    for _ in range(5):
        send_cmd(sock, addr, 0.0, 0.0)
        time.sleep(0.01)


def settle(sock, addr, seconds):
    """Send 'stop' commands (send time 0) for a moment so the robot forgets the last run."""
    t_end = time.perf_counter() + seconds
    while time.perf_counter() < t_end:
        send_cmd(sock, addr, 0.0, 0.0)
        time.sleep(0.02)
        drain(sock)


def check_link(sock, addr):
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 3.0:
        send_cmd(sock, addr, 0.0, 0.0)
        time.sleep(0.05)
        if drain(sock):
            return True
    return False


def link_test(sock, addr, seconds=10.0):
    """Motors OFF. Measures how good the WiFi link is before you run a test."""
    drain(sock)
    t0 = time.perf_counter()
    k, rtts, arrivals = 0, [], []
    while True:
        target = k * sc.DT
        while time.perf_counter() - t0 < target:
            time.sleep(0.001)
        now = time.perf_counter() - t0
        if now > seconds:
            break
        for seq, echo_t, hold_s, rl, rr, fs in drain(sock):
            arrivals.append(now)
            if 0 < echo_t <= now:
                s = (now - echo_t) - hold_s
                if 0 <= s < 3:
                    rtts.append(s * 1000.0)
        send_cmd(sock, addr, 0.0, now)
        k += 1
    gaps = np.diff(arrivals) if len(arrivals) > 1 else np.array([seconds])
    loss = max(0.0, 1.0 - len(arrivals) / (seconds * 50.0)) * 100.0
    p95 = float(np.percentile(rtts, 95)) if rtts else float("nan")
    print(f"Link test ({seconds:.0f} s, motors off):")
    print(f"  feedback lost      : {loss:.1f} %   (3-6 % is normal)")
    print(f"  round trip         : mean {np.mean(rtts):.0f} ms, 95% under {p95:.0f} ms, worst {np.max(rtts):.0f} ms")
    print(f"  longest silence    : {np.max(gaps) * 1000:.0f} ms")
    good = loss < 12 and np.max(gaps) < 0.15 and p95 < 100     # 3-6 % always shows: the robot sends slightly under 50/s
    print("  verdict            :", "GOOD - go ahead and test" if good else
          "POOR - move the phone/PC closer, close other apps, or use the PC hotspot, then test again")
    return good


def battery_check(sock, addr):
    """Poor man's battery meter: run both motors at the 80% duty cap for 4 s and read the speed.
    A weak battery gives a lower top speed. Reference = speeds measured with fresh cells."""
    REF = {"left": 138.0, "right": 142.0}          # RPM at duty 0.8 in the first step test
    print("Battery check: wheels will spin at full allowed power for 4 s (keep them off the ground)...")
    drain(sock)
    t0 = time.perf_counter()
    k, left, right = 0, [], []
    while True:
        target = k * sc.DT
        while time.perf_counter() - t0 < target:
            time.sleep(0.001)
        now = time.perf_counter() - t0
        if now > 4.0:
            break
        for seq, echo_t, hold_s, rl, rr, fs in drain(sock):
            if now > 2.0:                          # ignore the speed-up
                left.append(rl); right.append(rr)
        send_cmd(sock, addr, 0.8, now)
        k += 1
    stop_robot(sock, addr)
    if not left:
        print("No feedback received - run --linktest first.")
        return
    l, r = float(np.median(left)), float(np.median(right))
    print(f"  left wheel : {l:5.0f} RPM  ({l / REF['left'] * 100:3.0f} % of fresh-cell speed)")
    print(f"  right wheel: {r:5.0f} RPM  (reading may be unreliable: right sensor was not checked)")
    pct = l / REF["left"] * 100
    if pct >= 92:
        print("  verdict: BATTERY OK - go ahead")
    elif pct >= 80:
        print("  verdict: BATTERY GETTING LOW - run one short test, then recharge")
    else:
        print("  verdict: BATTERY FLAT - recharge or swap the cells before testing")


def wheel_value(wheel, rl, rr):
    return rl if wheel == "left" else rr if wheel == "right" else 0.5 * (rl + rr)


def run_once(sock, addr, mode, profile, rtt_ms, args):
    n = int(round(args.duration / sc.DT))
    ctrl = make_controller(mode, args.fixed_ms)
    d = delay_profile(profile, rtt_ms, n)
    cmd_dl, fb_dl = DelayLine(), DelayLine()
    y_seen, y_true, rl_last, rr_last, fs_last = 0.0, 0.0, 0.0, 0.0, 0
    rows = []
    late_max = 0.0
    n_fb, last_arr, max_gap = 0, None, 0.0
    settle(sock, addr, 0.6)
    t0 = time.perf_counter()
    try:
        for k in range(n):
            target = k * sc.DT
            while True:                                   # precise 20 ms tick
                now = time.perf_counter() - t0
                if now >= target:
                    break
                if target - now > 0.002:
                    time.sleep(target - now - 0.0015)
            late_max = max(late_max, now - target)

            # 1. feedback that physically arrived -> into the injected delay
            for seq, echo_t, hold_s, rl, rr, fs in drain(sock):
                n_fb += 1
                if last_arr is not None:
                    max_gap = max(max_gap, now - last_arr)
                last_arr = now
                rl_last, rr_last, fs_last = rl, rr, fs
                y_true = wheel_value(args.wheel, rl, rr)
                fb_dl.push(now, (echo_t, hold_s, rl, rr), d[k])
            # 2. feedback released by the injected delay -> what the controller sees
            rtt_sample = None
            rtt_raw = None
            ready = fb_dl.pop_ready(now)
            if ready:
                echo_t, hold_s, rl, rr = ready[-1]
                y_seen = wheel_value(args.wheel, rl, rr)
                # Only believe a delay sample that makes sense: the echoed send time must be
                # from THIS run (0 < echo_t <= now) and the delay between 0 and 3 s.
                # (A stale echo from the previous run gave negative delays before.)
                if 0 < echo_t <= now:
                    s = (now - echo_t) - hold_s
                    if 0.0 <= s <= 3.0:
                        rtt_raw = s
                        # + the lag of the robot's speed measurement (not part of the network delay)
                        rtt_sample = s + args.meas_lag_ms / 1000.0
            # 3. controller
            r = sc.default_setpoint(now)
            u = ctrl.update(r, y_seen, sc.DT, rtt_sample=rtt_sample)
            u_send = min(max(u, 0.0), 0.8)               # the robot only drives forward
            # 4. command -> injected delay -> network
            _seq[0] += 1
            cmd_dl.push(now, CMD.pack(_seq[0], float(u_send), float(now)), d[k])
            for pkt in cmd_dl.pop_ready(now):
                safe_send(sock, pkt, addr)
            rows.append((target, r, u_send, y_true, y_seen, rl_last, rr_last,
                         np.nan if rtt_raw is None else rtt_raw * 1000.0,
                         getattr(ctrl, "d_est", np.nan) * 1000.0, 2000.0 * d[k], fs_last))
    finally:
        stop_robot(sock, addr)
    a = np.array(rows, dtype=float)
    # The speed reading is noisy (about +/-10 RPM), which would make overshoot and settling
    # time meaningless. Metrics use a 0.3 s moving average of the measured speed.
    w = 15
    y_s = np.convolve(np.pad(a[:, 3], (w // 2, w - 1 - w // 2), mode="edge"), np.ones(w) / w, mode="valid")
    res = SimpleNamespace(t=a[:, 0], setpoint=a[:, 1], output=y_s)
    m = sc.metrics(res)
    noise = float(np.std(a[:, 3] - y_s))
    loss = max(0.0, 1.0 - n_fb / (args.duration * 50.0)) * 100.0
    return {"rows": a, "metrics": m, "noise": noise, "loss": loss, "gap_ms": max_gap * 1000.0, "late_ms": late_max * 1000.0, "mode": mode,
            "profile": profile, "rtt_ms": rtt_ms}


def fmt(m):
    st = "never" if m["settling_s"] is None else m["settling_s"]
    return (f"overshoot {m['overshoot_%']:>5}%  settling {str(st):>5} s  "
            f"off-target {m['time_off_target_%']:>5}%  IAE {m['IAE']:>7}")


def save_csv(run, tag):
    os.makedirs(DATA_DIR, exist_ok=True)
    path = os.path.join(DATA_DIR, f"hw_{tag}.csv")
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "setpoint_rpm", "duty", "rpm_true", "rpm_seen", "rpm_left", "rpm_right",
                    "rtt_measured_ms", "delay_estimate_ms", "rtt_injected_ms", "failsafe"])
        w.writerows(run["rows"])
    return path


def plot_group(runs, title, fname):
    os.makedirs(FIG_DIR, exist_ok=True)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(7.5, 6), sharex=True,
                                 gridspec_kw={"height_ratios": [1, 1.9]})
    colours = {"pid": RED, "cautious": ORANGE, "smith-fixed": GREY, "smith-adaptive": BLUE}
    names = {"pid": "Baseline PID", "cautious": "Cautious PID",
             "smith-fixed": "Smith, fixed delay", "smith-adaptive": "Adaptive Smith predictor"}
    ad = next((r for r in runs if r["mode"] == "smith-adaptive"), runs[0])
    t = ad["rows"][:, 0]
    a1.plot(t, ad["rows"][:, 9], color="#B7950B", lw=1.2, label="Injected round-trip delay")
    a1.plot(t, ad["rows"][:, 7], ".", color=GREY, ms=2, label="Measured by the robot loop")
    a1.plot(t, ad["rows"][:, 8], color=BLUE, lw=1.5, label="Estimated by the controller")
    a1.set_ylabel("Delay (ms)"); a1.grid(alpha=0.3); a1.legend(fontsize=7, loc="upper right")
    a2.plot(t, ad["rows"][:, 1], "k--", lw=1, label="Setpoint")
    for r in runs:
        a2.plot(r["rows"][:, 0], r["rows"][:, 3], color=colours[r["mode"]], lw=1.5, label=names[r["mode"]])
    a2.set_ylim(-20, 190); a2.set_ylabel("Wheel speed (RPM)"); a2.set_xlabel("Time (s)")
    a2.grid(alpha=0.3); a2.legend(fontsize=7, loc="upper right", ncol=2)
    a1.set_title(title, fontsize=10, loc="left")
    fig.tight_layout(); fig.savefig(os.path.join(FIG_DIR, fname), dpi=160); plt.close(fig)
    return os.path.join(FIG_DIR, fname)


def report(run):
    rtt = run["rows"][:, 7]
    rtt = rtt[~np.isnan(rtt)]
    meas = f"{np.mean(rtt):.0f} ms (min {np.min(rtt):.0f}, max {np.max(rtt):.0f})" if len(rtt) else "n/a"
    return (f"  {run['mode']:<15} {fmt(run['metrics'])}   measured RTT {meas}"
            f"   [speed noise {run['noise']:.1f} RPM, link: lost {run['loss']:.0f}%, longest silence {run['gap_ms']:.0f} ms]")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", required=True, help="robot IP address (from the Serial Monitor)")
    ap.add_argument("--port", type=int, default=4210)
    ap.add_argument("--mode", default="smith-adaptive",
                    choices=["pid", "cautious", "smith-fixed", "smith-adaptive"])
    ap.add_argument("--rtt-ms", type=float, default=0.0, help="injected round-trip delay (ms)")
    ap.add_argument("--profile", default="const", choices=["const", "drift", "trace"])
    ap.add_argument("--fixed-ms", type=float, default=200.0, help="delay assumed by smith-fixed")
    ap.add_argument("--wheel", default="mean", choices=["mean", "left", "right"])
    ap.add_argument("--duration", type=float, default=12.0)
    ap.add_argument("--meas-lag-ms", type=float, default=70.0,
                    help="lag of the speed measurement, added to the delay estimate (default 70)")
    ap.add_argument("--sweep", action="store_true", help="run the full comparison")
    ap.add_argument("--linktest", action="store_true", help="check the WiFi link quality (motors off)")
    ap.add_argument("--batterycheck", action="store_true", help="spin the wheels at full allowed power for 4 s and judge the battery")
    ap.add_argument("--repeats", type=int, default=1, help="with --sweep: repeat the whole sweep this many times")
    ap.add_argument("--conds", default="0,100,200,300,trace",
                    help="with --sweep: which delays to run, e.g. 200,300,trace")
    ap.add_argument("--tag", default=None, help="name for the saved files")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("", 0))
    sock.setblocking(False)
    addr = (args.ip, args.port)
    print(f"Checking the link to the robot at {args.ip}:{args.port} ...")
    if not check_link(sock, addr):
        sys.exit("No reply from the robot. Check: robot powered, Serial Monitor closed, "
                 "correct IP address, PC and robot on the same WiFi, firewall allows Python.")
    print("Robot is answering.\n")
    if args.linktest:
        link_test(sock, addr)
        return
    if args.batterycheck:
        battery_check(sock, addr)
        return

    try:
        if not args.sweep:
            tag = args.tag or f"{args.mode}_{args.profile}_{int(args.rtt_ms)}ms"
            print(f"Running {args.mode}, {args.profile} delay"
                  f"{'' if args.profile != 'const' else f' {args.rtt_ms:.0f} ms'} for {args.duration:.0f} s ...")
            run = run_once(sock, addr, args.mode, args.profile, args.rtt_ms, args)
            print(report(run))
            print("Saved:", save_csv(run, tag))
            print("Saved:", plot_group([run], f"{args.mode}, {args.profile} {args.rtt_ms:.0f} ms", f"hw_{tag}.png"))
            return

        modes = ["pid", "cautious", "smith-adaptive"]
        allc = {"0": ("const", 0), "100": ("const", 100), "200": ("const", 200),
                "300": ("const", 300), "trace": ("trace", 0)}
        chosen = [c.strip() for c in args.conds.split(",") if c.strip() in allc]
        conds = [(c, allc[c]) for c in chosen]
        lines = ["HARDWARE RESULTS (wheel: %s, setpoints 110 then 130 RPM, %.0f s per run, %d repeat(s))"
                 % (args.wheel, args.duration, args.repeats)]
        stats = {}                                           # (cond, mode) -> list of metric dicts
        for rep in range(1, args.repeats + 1):
            lines.append(f"\n##### repeat {rep} of {args.repeats}")
            for cname, (profile, rtt) in conds:
                label = "measured hotspot delay trace" if profile == "trace" else f"injected round trip {rtt} ms"
                lines.append(f"\n{label}")
                print(f"\n== {label}  (repeat {rep}/{args.repeats}) ==")
                runs = []
                for mode in modes:
                    run = run_once(sock, addr, mode, profile, rtt, args)
                    runs.append(run)
                    stats.setdefault((cname, mode), []).append(run)
                    save_csv(run, f"sweep_{mode}_{profile}_{rtt}ms_rep{rep}")
                    line = report(run)
                    print(line); lines.append(line)
                    time.sleep(3.0)                       # let the wheels stop
                plot_group(runs, label + f" (repeat {rep})", f"hw_sweep_{profile}_{rtt}ms_rep{rep}.png")
        # ---- summary: mean +/- standard deviation over the repeats ----
        names = {"pid": "Baseline PID", "cautious": "Cautious PID", "smith-adaptive": "Adaptive Smith"}
        lines.append("\nSUMMARY (mean +/- standard deviation over %d repeat(s))" % args.repeats)
        lines.append(f"{'condition':<14}{'controller':<16}{'off-target %':<18}{'IAE':<18}{'overshoot %':<14}")
        print("\n" + lines[-2]); print(lines[-1])
        for cname, _ in conds:
            for mode in modes:
                rs = stats[(cname, mode)]
                off = np.array([r["metrics"]["time_off_target_%"] for r in rs])
                iae = np.array([r["metrics"]["IAE"] for r in rs])
                ovs = np.array([r["metrics"]["overshoot_%"] for r in rs])
                row = (f"{(cname + ' ms') if cname != 'trace' else 'hotspot trace':<14}{names[mode]:<16}"
                       f"{off.mean():>6.1f} +/- {off.std():<6.1f}  {iae.mean():>6.1f} +/- {iae.std():<6.1f}  {ovs.mean():>6.1f}")
                lines.append(row); print(row)
        os.makedirs(DATA_DIR, exist_ok=True)
        with open(os.path.join(DATA_DIR, "hw_results.txt"), "w") as f:
            f.write("\n".join(lines) + "\n")
        print("\nSaved data/hw_results.txt, the CSV files in data/, and the figures in docs/figures/")
    except KeyboardInterrupt:
        print("\nStopped by you - motors off.")
    finally:
        stop_robot(sock, addr)


if __name__ == "__main__":
    main()
