# Autonomous Snowplow

## Project Overview

The **Autonomous Snowplow** is a robotic system designed to clear a defined area of simulated snow cubes while avoiding static and dynamic obstacles. The robot operates within a closed boundary marked with black tape and autonomously detects, navigates, and pushes lightweight wooden cubes outside the perimeter.

This project was developed as part of **SYSC 4805 – Computer Systems Design Lab (Fall 2025)** at **Carleton University**.

---

## Features

- Autonomous navigation within a taped boundary.
- Boundary detection using six analog line sensors with calibrated left/right thresholds.
- Obstacle detection using front and left ultrasonic sensors.
- Line-first safety behavior: stop, reverse, and pivot when the boundary is detected.
- Obstacle avoidance after the robot has entered the arena.
- Grace period after line detection to prevent outside objects from triggering false obstacle avoidance.
- Modular Arduino control logic for sensors, motors, and navigation behavior.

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

The main control software is located in the `Main/` directory.

### Arduino-Based Autonomous Snowplow Controller

File: `Main/snowplow_main.ino`

- Uses a single Arduino control loop for real-time robot behavior.
- Reads six analog line sensors to detect black tape boundaries.
- Uses ultrasonic sensors for close-range obstacle detection.
- Prioritizes boundary detection over obstacle avoidance for safety.
- Controls four DC motors using direction and PWM signals.
- Executes predefined avoidance maneuvers:
  - Stop
  - Reverse
  - Pivot turn
  - Resume forward motion
- Uses tuned thresholds and timing constants for reliable arena navigation.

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
- Line detection has highest priority to prevent the robot from leaving the boundary.
- When a boundary line is detected, the robot stops, reverses, turns right, and resumes motion.
- Obstacle detection is enabled only after the robot has encountered the boundary at least once.
- A delay after line detection prevents objects outside the arena from triggering false obstacle avoidance.
- The robot uses simple rule-based logic for forward motion, line avoidance, and obstacle avoidance.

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

All software in this project was written by Team Violet unless otherwise stated.

External code usage is below the 25% limit and limited to:

- Standard Arduino library functions such as `analogRead()`, `digitalWrite()`, `analogWrite()`, and `pulseIn()`
- Common ultrasonic distance conversion formula:  
  `distance = duration / 29 / 2`
- Basic hardware initialization patterns from official Arduino documentation

No third-party project codebases or previously published snowplow solutions were used. All control logic, including line detection, obstacle handling, motor control, timing constants, and avoidance behavior, was developed by the team.

---

# Team Members

**Team Violet (G12):**

- Adel Jaber
- Uchenna Obikwelu
- Chanwoo Oh 
- Varrahan Uthayan