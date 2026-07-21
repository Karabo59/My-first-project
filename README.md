# Predictive Control Architecture for Delay-Robust Remote Robot Operation

Final year project (Electrical Engineering, University of Johannesburg).

## Problem

When a robot is operated remotely over a network, round-trip latency is
uncertain and time-varying rather than fixed. This causes overshoot,
oscillation, and poor tracking if the controller doesn't account for it.
This project designs a predictive/model-based compensator that keeps the
robot stable and accurate despite unpredictable network delay.

## Repo structure

- `firmware/` — ESP32 Arduino sketches (motor driving, encoder reading, UDP comms)
- `operator/` — Python code that runs on the PC: delay injector, compensator, logging
- `docs/` — proposal, project plan, architecture notes, diagrams
- `data/` — logged test results (CSV/plots) — not committed, see .gitignore

## Status

Project setup in progress. See `docs/architecture.md` for the system design.
