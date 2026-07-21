# System architecture

## Overview

```
Operator PC              Delay injector           ESP32 controller         Motors & encoders
(predictive               (simulated               (motor + encoder            (physical
 compensator)              network delay)            driver)                    robot plant)

   |----------------------->|----------------------->|------------------------>|
   |        command                command                    drive
   |                                                                            |
   |<-----------------------|<------------------------|<-------------------------
              delayed sensor feedback (speed, heading)
```

- **Operator PC**: sends velocity/heading commands to the robot; runs the
  predictive compensator (Smith predictor / adaptive) using the plant model
  and the delayed feedback it receives.
- **Delay injector**: a software layer (not real bad WiFi) that buffers each
  packet and releases it after an artificial, randomised delay. Lets us test
  repeatably across a range of delay severities.
- **ESP32 controller**: dumb by design — reads encoders/IMU, drives motors via
  PWM, forwards data over UDP. Minimal logic here to keep embedded debugging
  simple.
- **Motors & encoders**: the physical plant being controlled.

## Communication

- Protocol: UDP (chosen over TCP to avoid retransmission/ordering delays
  contaminating the deliberately injected delay).
- Operator side: Python (`socket`/`asyncio`, numpy/scipy for control math,
  matplotlib for result plots).
- Robot side: Arduino C/C++ on ESP32.

## Build order (lowest risk first)

1. ESP32 WiFi connect + UDP ping-pong (no control logic).
2. Open-loop motor spin commanded from PC.
3. Encoder reading + real-time feedback to PC.
4. Basic closed-loop PID with negligible delay.
5. Software delay-injection layer (fixed, then time-varying).
6. Baseline PID under injected delay (demonstrates the problem).
7. Predictive compensator (Smith predictor / MPC) in simulation.
8. Compensator integrated with real hardware loop.
9. Online delay estimation (adapts to time-varying delay).
10. Systematic testing across delay severities + quantitative comparison.
