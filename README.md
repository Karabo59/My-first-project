# Predictive Control Architecture for Delay-Robust Remote Robot Operation

**An ESP32-based mobile robot project investigating predictive control and communication-delay compensation in remote robotic systems.**

## 1. Project Overview

Remote robot operation over wireless networks introduces communication delays that can negatively affect control-system performance. Delayed feedback can cause oscillations, overshoot and poor tracking when conventional controllers are used.

This project investigates a model-based predictive control approach using a Smith Predictor with adaptive delay estimation.

The developed system combines an ESP32-based mobile robot, wireless UDP communication, encoder-based wheel-speed measurement and a Python-based PC control application.

The adaptive Smith Predictor is experimentally evaluated against baseline PID and cautious control strategies under different communication-delay conditions.

## 2. Project Objectives

- Develop an ESP32-based remote robot control platform.
- Implement wireless communication between the robot and a PC.
- Measure wheel speed using encoder feedback.
- Investigate the effects of communication delays on control performance.
- Implement predictive control using a Smith Predictor.
- Investigate adaptive communication-delay estimation.
- Compare controller performance using experimental measurements.

## 3. System Architecture

The system consists of two main components.

### Robot-side hardware

- ESP32 microcontroller.
- L298N motor driver.
- Two DC geared motors.
- Encoder sensors for wheel-speed feedback.
- Wi-Fi communication.

### PC-side control software

- Python-based control application.
- UDP communication.
- PID and predictive controller implementations.
- Communication-delay injection and estimation.
- Experimental data logging and performance analysis.

## 4. Control Strategies

Three control approaches are investigated:

**Baseline PID Controller**

Provides a reference for evaluating the effects of communication delays on wheel-speed regulation.

**Cautious Controller**

An alternative control strategy included in the experimental comparisons.

**Adaptive Smith Predictor**

A model-based predictive control approach that uses a plant model and estimated communication delay to compensate for delayed feedback.

## 5. Technologies and Tools

| Category | Technology |
|---|---|
| Microcontroller | ESP32 |
| Programming | C++ / Arduino, Python |
| Motor driver | L298N |
| Communication | Wi-Fi, UDP |
| Control methods | PID, Smith Predictor |
| Feedback | Encoder-based speed measurement |
| Data analysis | CSV logging and Python |
- Python 3.14.6

## 6. Experimental Evaluation

Experiments investigate controller performance under different injected communication-delay conditions.

Available experimental datasets include:

- Baseline PID at 200 ms delay.
- Baseline PID at 300 ms delay.
- Cautious controller at 0 ms delay.
- Cautious controller at 200 ms delay.
- Adaptive Smith Predictor at 300 ms delay.

Performance is evaluated using:

- Mean Absolute Error (MAE).
- Root Mean Square Error (RMSE).
- Integral Absolute Error (IAE).
- Percentage of time outside the tracking tolerance.
- Measured and estimated communication delay.

The experimental datasets are available in the `data/` directory.

## 7. Experimental Results and Visualisation

Experimental results are documented using plots generated from the robot's recorded measurements.

### Main Controller Demonstration

**Baseline PID — 300 ms injected delay**

![Baseline PID](docs/figures/hw_demo_pid.png)

**Adaptive Smith Predictor — 300 ms injected delay**

![Adaptive Smith Predictor](docs/figures/hw_demo_smith.png)

### Constant Communication-Delay Experiments

The experimental figures cover constant injected delays of 0 ms, 100 ms, 200 ms and 300 ms, including repeated trials where available.

### Variable-Delay Experiments

Additional experiments investigate controller behaviour under trace-based communication-delay conditions.

### Plant Model Identification

The step-response fitting experiment is documented in `docs/figures/step_test_fit.png`.

All original experimental plots are retained in `docs/figures/`.

## 8. Repository Structure

```text
My-first-project/
│
├── data/                 # Experimental CSV datasets
│
├── docs/                 # Architecture and project documentation
│
├── firmware/             # ESP32 Arduino firmware and tests
│
├── operator/             # Python control and simulation software
│   ├── control_robot.py
│   ├── sim_core.py
│   ├── delay_injector.py
│   ├── demo_run.py
│   └── requirements.txt
│
├── .gitignore
└── README.md
```

## 9. Project Status

The ESP32 robot platform, PC-side control software and initial experimental tests have been developed.

Experimental evaluation and technical documentation are ongoing.

## 10. Future Improvements

- Conduct repeated experiments under identical conditions.
- Investigate adaptive delay-estimation accuracy.
- Evaluate performance under varying communication delays.
- Expand quantitative controller comparisons.
- Improve experimental visualisation and reporting.

## 11. Author

**Electrical Engineering Graduate**  
University of Johannesburg

**Project:** Predictive Control Architecture for Delay-Robust Remote Robot Operation

## Project Poster

The project poster summarises the engineering problem, system architecture, hardware platform, predictive control approach and experimental findings.

![Project Poster](docs/poster/project-poster.webp) 

