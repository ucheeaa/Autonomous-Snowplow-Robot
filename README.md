# Autonomous Snowplow

## Project Overview

The **Autonomous Snowplow** is a robotic system designed to clear a defined area of simulated snow cubes while avoiding static and dynamic obstacles. The robot operates within a closed boundary marked with black tape and autonomously detects, navigates, and pushes lightweight wooden cubes outside the perimeter.

This project was developed as part of **SYSC 4805 – Computer Systems Design Lab (Fall 2025)** at **Carleton University**.

---

## Features

- Autonomous navigation within a taped boundary.
- Smart line detection using six analog line sensors with independent left/right thresholds.
- Obstacle avoidance using three ultrasonic sensors with median filtering and hit counters.
- Coverage-based cruise behavior using timed straight motion and controlled turns.
- Grace period after obstacle detection to prevent repeated triggers.
- Modular, task-based architecture using FreeRTOS.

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
Each subsystem was validated independently before full integration.

| Component | Description | Link |
|---------|-------------|------|
| Encoders | Rotation and speed validation tests | [Encoders](Testing/Components/Encoders) |
| IR Sensor | Short-range detection and calibration | [IR Sensor](Testing/Components/IR%20Sensor) |
| Line Sensor | Threshold tuning and reflectivity tests | [Line Sensor](Testing/Components/Line%20Sensor) |
| Motors | PWM control and direction validation | [Motors](Testing/Components/Motors) |
| Ultrasonic Sensors | Distance consistency and filtering | [Ultrasonic Sensors](Testing/Components/Ultrasonic%20Sensors) |
| Watchdog | Watchdog timeout and recovery tests | [Watchdog](Testing/Components/Watchdog) |

---

# Main Control Software

Our project uses a **single FreeRTOS-based control implementation**, located in the
`Main/` directory.

### **FreeRTOS-Based Autonomous Controller**
File: `Main/FreeRTOS_Prototype.ino`

- FreeRTOS architecture with concurrent, independent tasks
- Dedicated tasks for:
  - Line sensor sampling and threshold evaluation
  - Ultrasonic obstacle detection
  - Motor command execution
  - High-level decision and strategy logic
- Shared robot state protected using mutexes
- Motor commands issued through thread-safe queues
- Robust line detection using independent left/right thresholds
- Ultrasonic-based obstacle avoidance:
  - Median-of-three filtering removes spurious echoes
  - Hit counters require multiple confirmations before triggering
- Coverage-oriented cruise behavior with timed straight segments and controlled turns
- Grace period after obstacle events to avoid rapid re-triggering
- Modular structure improves responsiveness and maintainability

---

# System Architecture

## Sensor Layer
- **Line Sensors (6 total)**  
  - Analog reflectance sensors  
  - Separate thresholds for left and right banks
- **Ultrasonic Sensors (3 total)**  
  - Front, left, and right placement  
  - Median filtering and hit counters  
  - Rejects invalid distance readings (<3 cm and >150 cm)

## Control Logic Layer
- Line detection has highest priority (boundary protection)
- Obstacle avoidance uses direction-aware turning logic
- Cruise behavior provides systematic area coverage
- FreeRTOS task scheduling ensures responsive sensor handling

## Motor Control Layer
- Abstracted motor interface (forward, reverse, pivot turns)
- Non-skid in-place turning
- PWM-based speed control

## Supervisory Layer
- Grace period following obstacle avoidance
- Cruise timing supervision
- Prevents repeated reactions to the same obstacle

---

# Development Workflow

### Labs 6–10

All subsystems were developed and validated independently before integration:

- Encoders — rotation consistency and speed verification
- Line sensors — threshold tuning and reflectivity profiling
- Ultrasonics — distance filtering and validation
- Motors — forward, reverse, and pivot motion tests
- Watchdog — system recovery testing

### Integration Process

1. Motor control and basic movement validation  
2. Line sensor integration with boundary avoidance behavior  
3. Front ultrasonic obstacle detection  
4. Full multi-direction ultrasonic avoidance logic  
5. Integration of cruise behavior with safety logic  

---

# Demo Behavior Summary

- **Line-first safety:** any triggered line sensor causes immediate stop, backup, and pivot turn
- **Obstacle avoidance:**
  - Left obstacle → turn right
  - Right obstacle → turn left
  - Front or multiple obstacles → turn right
- **Cruise behavior:**
  - Timed straight motion
  - Controlled turns for coverage
- **Grace period:** prevents immediate re-detection after obstacle events

---

# Code Attribution

All software in this project was written by **Team Violet** unless otherwise stated.

External code usage is **below the 25% limit** and limited to:
- Standard Arduino library functions (e.g., `analogRead()`, `digitalWrite()`, `pulseIn()`)
- Common ultrasonic distance conversion formula:  
  `distance = duration / 29 / 2`
- Basic hardware initialization patterns from official Arduino documentation

No third-party project codebases or previously published snowplow solutions were used.
All control logic—including task structure, thresholds, filtering, cruise design,
and avoidance behavior—was developed by the team.

---

# Team Members

**Team Violet (G12):**

- Adel Jaber — 101228596  
- Uchenna Obikwelu — 101241887  
- Chanwoo Oh — 101118334  
- Varrahan Uthayan — 101229572
