"""
Core simulation pieces for the delay-robust remote robot project.

Everything here runs in SIMULATED time (no real clock, no hardware), so
results are repeatable and fast. The structure mirrors the real system:

    controller (operator PC) --> [command link] --> motor plant (robot)
    controller (operator PC) <-- [feedback link] <-- motor plant (robot)

Each link delays every packet by a (possibly time-varying) amount, which is
exactly what the real WiFi connection will do to us.

Later steps (Smith predictor, delay estimator) plug in as new controller
classes with the same update(setpoint, measurement, dt) interface.
"""

import math
import random
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import numpy as np

DT = 0.02  # control/simulation step: 20 ms = 50 Hz


# --------------------------------------------------------------------------
# Plant: DC motor + wheel, modelled as a first-order lag
# --------------------------------------------------------------------------
class MotorPlant:
    """tau * dw/dt = gain * u - w

    w    : wheel speed (RPM)
    u    : PWM duty in [-u_limit, +u_limit]  (capped, e.g. 0.8 to protect
           the 3-6V motors when running from ~8V)
    gain : steady-state RPM per unit duty
    tau  : time constant in seconds (how quickly the wheel speeds up)

    dead_zone : duty below which the motor does not move (static friction
                plus the L298N voltage drop). Above it the speed rises
                linearly:  speed_ss = gain * (|u| - dead_zone)

    The defaults are placeholders for a typical TT motor. The real values
    come from the step test: run capture_step.py then fit_plant.py, which
    prints a ready-made MotorPlant(...) line to paste in.
    """

    def __init__(self, gain: float = 175.0, tau: float = 0.07, u_limit: float = 0.8,
                 dead_zone: float = 0.0):
        self.gain = gain
        self.tau = tau
        self.u_limit = u_limit
        self.dead_zone = dead_zone
        self.w = 0.0

    def step(self, u: float, dt: float) -> float:
        u = max(-self.u_limit, min(self.u_limit, u))
        u_eff = math.copysign(max(0.0, abs(u) - self.dead_zone), u)   # dead zone
        a = math.exp(-dt / self.tau)          # exact discretisation
        self.w = a * self.w + (1.0 - a) * self.gain * u_eff
        return self.w


# --------------------------------------------------------------------------
# Baseline controller: plain PID, tuned as if there were NO network delay
# --------------------------------------------------------------------------
class PID:
    def __init__(self, kp: float, ki: float, kd: float = 0.0, u_limit: float = 0.8):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.u_limit = u_limit
        self.integral = 0.0
        self.prev_error: Optional[float] = None

    def update(self, setpoint: float, measurement: float, dt: float, rtt_sample=None) -> float:
        error = setpoint - measurement
        deriv = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error

        # integrate, but clamp so the integral can't wind up past saturation
        self.integral += error * dt
        if self.ki > 0:
            lim = self.u_limit / self.ki
            self.integral = max(-lim, min(lim, self.integral))

        u = self.kp * error + self.ki * self.integral + self.kd * deriv
        return max(-self.u_limit, min(self.u_limit, u))


# --------------------------------------------------------------------------
# Simulated network link (works in simulated time)
# --------------------------------------------------------------------------
class SimLink:
    """One direction of the network. Packets are released after a delay and
    may be dropped. The receiver always holds the NEWEST packet delivered so
    far (older packets arriving late are ignored)."""

    def __init__(self, drop_rate: float = 0.0, initial: float = 0.0, seed: int = 0):
        self.drop_rate = drop_rate
        self.rng = random.Random(seed)
        self.queue: List[tuple] = []          # (release_time, send_time, value)
        self.last_value = initial
        self.last_send_time = -1.0
        self.updated = False                  # True if the last receive() brought a NEW packet

    def send(self, t: float, value: float, delay: float) -> None:
        if self.rng.random() < self.drop_rate:
            return
        self.queue.append((t + max(0.0, delay), t, value))

    def receive(self, t: float):
        self.updated = False
        arrived = [q for q in self.queue if q[0] <= t]
        self.queue = [q for q in self.queue if q[0] > t]
        for _, sent, value in sorted(arrived, key=lambda q: q[1]):
            if sent > self.last_send_time:
                self.last_send_time = sent
                self.last_value = value
                self.updated = True
        return self.last_value


# --------------------------------------------------------------------------
# Delay profiles (one value per simulation step)
# --------------------------------------------------------------------------
def constant_delay(n_steps: int, one_way: float) -> np.ndarray:
    return np.full(n_steps, one_way)


def varying_delay(n_steps: int, dt: float, mean: float, swing: float,
                  jitter: float = 0.01, period: float = 6.0, seed: int = 1) -> np.ndarray:
    """Slowly drifting delay (sine) plus random jitter, never below zero.
    mean/swing/jitter are one-way delays in seconds."""
    rng = np.random.default_rng(seed)
    t = np.arange(n_steps) * dt
    slow = swing * np.sin(2 * np.pi * t / period)
    noise = jitter * rng.standard_normal(n_steps)
    return np.clip(mean + slow + noise, 0.0, None)



# --------------------------------------------------------------------------
# Smith predictor with optional online delay estimation
# --------------------------------------------------------------------------
class SmithPredictor:
    """PI controller acting on a Smith-predicted error.

    The controller keeps its own model of the motor and feeds back

        y_pred(t) = y_measured(t) + w_model(t) - w_model(t - d_est)

    so that, if the model and the delay estimate are right, the network delay
    disappears from the loop. The controller gains are the SAME as the
    baseline PID, so the comparison isolates the effect of the compensation.

    adaptive=False : d_est stays at d_init (classic fixed-delay Smith predictor)
    adaptive=True  : d_est follows the measured round-trip delay
                     (median of the last `median_n` samples, then an
                     exponential filter: factor alpha_up when the delay is
                     rising, alpha_down when it is falling. Overestimating the
                     delay is much less harmful than underestimating it, so a
                     fast-up / slow-down filter is the safer choice.)
    """

    def __init__(self, kp: float, ki: float, model: Optional[MotorPlant] = None,
                 d_init: float = 0.0, adaptive: bool = True, alpha: float = 0.2,
                 median_n: int = 1, d_max: float = 1.5, u_limit: float = 0.8,
                 alpha_up: Optional[float] = None, alpha_down: Optional[float] = None):
        self.kp, self.ki, self.u_limit = kp, ki, u_limit
        self.alpha_up = alpha if alpha_up is None else alpha_up        # rise speed
        self.alpha_down = alpha if alpha_down is None else alpha_down  # fall speed
        self.model = model or MotorPlant(gain=160.0, tau=0.04)   # deliberately LOW tau: the safe direction
        self.d_est = d_init
        self.adaptive, self.alpha, self.median_n, self.d_max = adaptive, alpha, median_n, d_max
        self.integral = 0.0
        self.hist = [0.0]                 # model output, one value per step; hist[-1] is "now"
        self.recent: List[float] = []
        self._first = True

    def _model_delayed(self, dt: float) -> float:
        idx = (len(self.hist) - 1) - self.d_est / dt      # fractional step index d_est ago
        if idx <= 0:
            return self.hist[0]
        i0 = int(math.floor(idx)); frac = idx - i0
        return self.hist[i0] * (1 - frac) + self.hist[min(i0 + 1, len(self.hist) - 1)] * frac

    def update(self, setpoint: float, measurement: float, dt: float, rtt_sample=None) -> float:
        if self.adaptive and rtt_sample is not None:
            sample = max(0.0, min(self.d_max, rtt_sample))
            self.recent = (self.recent + [sample])[-self.median_n:]
            filtered = float(np.median(self.recent))
            if self._first:
                self.d_est, self._first = filtered, False
            else:
                a = self.alpha_up if filtered > self.d_est else self.alpha_down
                self.d_est = (1.0 - a) * self.d_est + a * filtered

        y_pred = measurement + self.hist[-1] - self._model_delayed(dt)
        error = setpoint - y_pred

        self.integral += error * dt
        if self.ki > 0:
            lim = self.u_limit / self.ki
            self.integral = max(-lim, min(lim, self.integral))
        u = self.kp * error + self.ki * self.integral
        u = max(-self.u_limit, min(self.u_limit, u))

        self.hist.append(self.model.step(u, dt))          # model sees the command with NO delay
        return u


def jump_delay(n_steps: int, dt: float, seed: int, rtt_median: float = 0.20, sigma: float = 0.5,
               hold_mean: float = 0.4, rtt_max: float = 0.8) -> np.ndarray:
    """Synthetic abrupt-jump delay: the one-way delay is piecewise constant, with
    log-normally distributed round-trip levels and exponentially distributed hold
    times. Used to tune the delay estimator on data that is NOT the measured trace."""
    rng = np.random.default_rng(seed)
    out = np.zeros(n_steps); k = 0
    while k < n_steps:
        rtt = float(np.clip(rng.lognormal(np.log(rtt_median), sigma), 0.03, rtt_max))
        steps = max(1, int(round(max(0.1, rng.exponential(hold_mean)) / dt)))
        out[k:k + steps] = rtt / 2.0
        k += steps
    return out


# Round-trip times (ms) measured from the ESP32 over a phone hotspot, 20 UDP pings
HOTSPOT_RTT_MS = [139.9, 59.5, 104.3, 311.9, 240.7, 194.3, 89.6, 297.8, 105.4, 274.1,
                  145.2, 297.1, 205.4, 319.0, 288.8, 102.1, 118.3, 800.1, 417.0, 105.6]


def trace_delay(n_steps: int, dt: float, rtt_ms=HOTSPOT_RTT_MS, gap: float = 0.1) -> np.ndarray:
    """One-way delay following a measured RTT series: each measured value is
    held for (its RTT + the ping spacing), and the series repeats."""
    out = np.zeros(n_steps); k = 0; i = 0
    while k < n_steps:
        rtt = rtt_ms[i % len(rtt_ms)] / 1000.0
        steps = max(1, int(round((rtt + gap) / dt)))
        out[k:k + steps] = rtt / 2.0
        k += steps; i += 1
    return out

# --------------------------------------------------------------------------
# Simulation loop
# --------------------------------------------------------------------------
@dataclass
class SimResult:
    t: np.ndarray
    setpoint: np.ndarray
    output: np.ndarray        # true wheel speed (what the robot really does)
    measured: np.ndarray      # what the controller sees (delayed)
    command: np.ndarray       # controller output
    rtt: np.ndarray           # round-trip delay at each step (s)
    d_est: Optional[np.ndarray] = None   # controller's delay estimate (if it has one)


def default_setpoint(t: float) -> float:
    """Step to 110 RPM at 0.5 s, then up to 130 RPM at 6 s (inside the measured motor range)."""
    if t < 0.5:
        return 0.0
    if t < 6.0:
        return 110.0
    return 130.0


def simulate(controller, cmd_delay: np.ndarray, fb_delay: np.ndarray,
             t_end: float = 12.0, dt: float = DT,
             setpoint_fn: Callable[[float], float] = default_setpoint,
             plant: Optional[MotorPlant] = None,
             drop_rate: float = 0.0, seed: int = 0) -> SimResult:
    plant = plant or MotorPlant()
    n = int(round(t_end / dt))
    assert len(cmd_delay) >= n and len(fb_delay) >= n, "delay arrays too short"

    # Packets carry extra fields so the PC can measure the round-trip delay:
    #   command  : (duty, send_time_on_PC)
    #   feedback : (speed, echoed_command_send_time, how_long_robot_held_it)
    cmd_link = SimLink(drop_rate, (0.0, None), seed)
    fb_link = SimLink(drop_rate, (0.0, None, 0.0), seed + 1)
    echo_sent, rx_time = None, None          # robot side: newest command's send time / arrival time

    t_arr = np.arange(n) * dt
    r_arr = np.zeros(n); y_arr = np.zeros(n); m_arr = np.zeros(n); u_arr = np.zeros(n)
    d_arr = np.full(n, np.nan)

    for k in range(n):
        t = t_arr[k]
        u_at_robot, cmd_sent = cmd_link.receive(t)    # robot uses latest arrived command
        if cmd_link.updated:
            echo_sent, rx_time = cmd_sent, t
        y = plant.step(u_at_robot, dt)                # robot moves
        hold = 0.0 if rx_time is None else t - rx_time
        fb_link.send(t, (y, echo_sent, hold), fb_delay[k])   # robot reports speed + echo
        y_seen, e_sent, e_hold = fb_link.receive(t)   # controller sees latest arrived report
        rtt_sample = None
        if fb_link.updated and e_sent is not None:
            rtt_sample = (t - e_sent) - e_hold        # = command delay + feedback delay
        r = setpoint_fn(t)
        u = controller.update(r, y_seen, dt, rtt_sample=rtt_sample)   # controller decides
        cmd_link.send(t, (u, t), cmd_delay[k])        # command sent to robot
        r_arr[k], y_arr[k], m_arr[k], u_arr[k] = r, y, y_seen, u
        d_arr[k] = getattr(controller, "d_est", np.nan)

    return SimResult(t_arr, r_arr, y_arr, m_arr, u_arr, cmd_delay[:n] + fb_delay[:n], d_arr)


# --------------------------------------------------------------------------
# Performance metrics (so "worse" and "better" are numbers, not opinions)
# --------------------------------------------------------------------------
def metrics(res: SimResult, step_start: float = 0.5, step_end: float = 6.0) -> dict:
    """Metrics for the first step (0 -> 110 RPM) plus an overall error figure."""
    t, r, y = res.t, res.setpoint, res.output
    target = r[(t >= step_start) & (t < step_end)][0]
    win = (t >= step_start) & (t < step_end)

    overshoot = max(0.0, (y[win].max() - target) / target * 100.0)

    # settling time: last time the output was outside the +/-5% band
    outside = np.where(np.abs(y[win] - target) > 0.05 * target)[0]
    if len(outside) == 0:
        settling = 0.0
    else:
        last = outside[-1]
        settling = np.nan if last >= win.sum() - 1 else t[win][last] - step_start

    # whole-run check: how much of the time is the wheel more than 10% away
    # from its target? (ignore the first 1 s after each setpoint change,
    # where some transient is normal for any controller)
    grace = 1.0
    mask = t >= step_start
    for tc in (step_start, step_end):
        mask &= ~((t >= tc) & (t < tc + grace))
    off = (np.abs(r - y) > 0.10 * np.abs(r)) & mask
    pct_off = float(off.sum() / mask.sum() * 100.0)
    oscillating = bool(pct_off > 25.0)     # sustained oscillation / instability

    iae = float(np.sum(np.abs(r - y)) * (t[1] - t[0]))   # integral of absolute error

    return {
        "overshoot_%": round(float(overshoot), 1),
        "settling_s": None if np.isnan(settling) else round(float(settling), 2),
        "time_off_target_%": round(pct_off, 1),
        "oscillating": oscillating,
        "IAE": round(iae, 1),
    }
