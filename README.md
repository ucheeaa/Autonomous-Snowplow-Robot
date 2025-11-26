# Autonomous Snowplow

## Project Overview

The **Autonomous Snowplow** is a robotic system designed to clear a defined area of simulated snow cubes while avoiding static and dynamic obstacles. The robot operates within a closed boundary marked with black tape and is capable of autonomously detecting, navigating, and pushing lightweight wooden cubes outside the perimeter.

This project was developed as part of **SYSC 4805 – Computer Systems Design Lab (Fall 2025)** at **Carleton University**.

---

## Features

- Autonomous navigation within a taped boundary.
- Reliable line detection using six analog line sensors (L/R thresholds).
- Obstacle avoidance using three ultrasonic sensors with median filtering + hit counters.
- Coverage-based cruise pattern using timed straight runs and alternating turn sizes.
- Smooth behavior switching using a grace period after obstacle events.
- Modular sensor and motor handlers for maintainability and testing.

---

## Specifications

- **Testing area:** ~6 m² (approx. 2.5 × 2.5 m)
- **Snow simulation:** Wooden cubes (20 mm)
- **Robot size limit:** 226 × 262 × 150 mm  
  **Our robot:** 176 × 232 × 79.5 mm  
  (Optional plow can extend 50 mm width, 30 mm forward)
- **Speed limit:** 30 cm/s
- **Max runtime:** 5 minutes

---

## Penalty Conditions

- Exceeding robot dimensions → −20 cubes per cm
- Minor obstacle hit (no movement) → −5 cubes
- Strong obstacle hit (object moves) → −10 cubes
- Wheels outside boundary (>5 cm) → −5 cubes
- Manual adjustments → −10 cubes
- Exceeding speed limit → −10 cubes

---

# Code Structure

All development followed a modular, test-driven workflow.  
Below are all component-level testing folders:

| Component | Description | Link |
|----------|-------------|------|
| Encoders | Rotation + speed validation tests | [Encoders](Testing/Components/Encoders) |
| IR Sensor | Short-range detection + calibration | [IR Sensor](Testing/Components/IR%20Sensor) |
| Line Sensor | Threshold tuning + reflectivity tests | [Line Sensor](Testing/Components/Line%20Sensor) |
| Motors | Motor output + PWM validation | [Motors](Testing/Components/Motors) |
| Ultrasonic Sensors | Distance consistency + filtering tests | [Ultrasonic Sensors](Testing/Components/Ultrasonic%20Sensors) |
| Watchdog | Watchdog recovery tests | [Watchdog](Testing/Components/Watchdog) |

---

# Main Control Software

Our project includes **two implementations**, both stored in the `Main/` directory:

### 1. **Bare-Metal Final Controller**  
File: `Main/main.ino`  
- Reliable real-time performance  
- Smart line detection  
- Median-filtered ultrasonic avoidance  
- 6-step cruise pattern (L-small → L-med → L-large → R-small → R-med → R-large)  
- No resets after events (prevents corner hugging)  
- Grace period after obstacles  
- Fully tested on hardware

### 2. **FreeRTOS Prototype**  
File: `Main/FreeRTOS_Prototype.ino`  
- Separate RTOS tasks for line sensors, ultrasonic sensors, motor control, and strategy  
- Mutex-protected shared state  
- Motor commands passed through queue  
- Cruise + obstacle logic implemented as a low-priority control loop  
- Works but misses some detections; not stable enough for final demo  
- Included for completeness and partial marks

---

# System Architecture

## Sensor Layer
- **Line sensors (6 total)**: Separate thresholds for left and right banks  
- **Ultrasonics (front, left, right)**:  
  - Median-of-three filtering removes spikes  
  - Hit counters require 3 confirmations before triggering  
  - Rejects <3 cm echoes and >150 cm anomalies

## Control Logic Layer
- Line-first priority (boundary protection)
- Obstacle avoidance with direction-based turning
- Cruise coverage pattern:
  - 14 s straight segments  
  - 6-step alternating turn sizes  
  - Pattern continues even after events (better coverage)

## Motor Control Layer
- Abstracted drive functions (forward/left/right/backward)
- Non-skid pivot turning
- PWM control for smooth motion

## Supervisory Layer
- Grace period after obstacles
- Manages cruise timing
- Prevents rapid re-triggering on the same object

---

# Development Workflow

### Labs 6–10
All component testing completed individually before final integration.

- **Encoders** — rotation consistency verified  
- **Line sensors** — threshold tuning and reflectivity profiling  
- **Ultrasonics** — median filtering and validation  
- **Motors** — forward, reverse, pivot turn  
- **Watchdog** — recovery tests

### Integration Steps

1. **Motors only** – basic forward, reverse, and turning.
2. **Add line sensors** – line detection triggers stop → backup → turn.
3. **Add front ultrasonic** – simple stop/backup for close obstacles.
4. **Add full obstacle avoidance** – 3 ultrasonics with filtering and directional turns.
5. **Add cruise pattern** – timed straight drive + turn cycle combined with safety logic.

---

# Demo Behavior Summary

- **Line-first safety:** any sensor above threshold triggers reversal and pivot  
- **Obstacle awareness:**  
  - Left obstacle → turn right  
  - Right obstacle → turn left  
  - Front/both → turn right  
- **Cruise pattern:**  
  - Straight for 14 s  
  - Then one of six alternating turns  
- **Grace period:**  
  - After obstacle avoidance, robot drives straight briefly to avoid re-triggering

---

# Code Attribution

All software in this project was written by **Team Violet** unless otherwise stated.  
External code usage is **below the 25% limit** and is limited to:

- Standard Arduino library functions (e.g., `analogRead()`, `digitalWrite()`, `pulseIn()`)
- Common formulas such as converting ultrasonic echo duration to distance  
  (`distance = duration / 29 / 2`)
- Basic hardware initialization patterns from official Arduino documentation

No third-party code, external project templates, or previously published snowplow codebases were used.  
All control logic—including line detection thresholds, ultrasonic filtering, cruise pattern design,  
motor control, hit counters, and obstacle handling—was developed by our team.

---

# Team Members

Team Violet (G12):
- **Adel Jaber — 101228596**  
- **Uchenna Obikwelu — 101241887**  
- **Chanwoo Oh — 101118334**  
- **Varrahan Uthayan — 101229572**
