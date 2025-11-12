# Autonomous Snowplow

## Project Overview

The **Autonomous Snowplow** is a robotic system designed to clear a defined area of simulated snow cubes while avoiding static and dynamic obstacles. The robot operates within a closed boundary marked with black tape and is capable of autonomously detecting, navigating, and pushing lightweight wooden cubes outside the perimeter.

This project was developed as part of **SYSC 4805 – Computer Systems Design Lab (Fall 2025)** at **Carleton University**.

---

## Features

* Autonomous navigation within a black-tape enclosed area.
* Obstacle avoidance for both fixed and moving obstacles.
* Snow-clearing using an optional, custom-designed plow.
* Modular sensor function handlers for easy system updates and testing.
* Performance evaluation based on the number of snow cubes successfully pushed out.

---

## Specifications

* **Testing area:** ~6 m² (approx. 2.5 x 2.5 m square or similar rectangular space)
* **Snow simulation:** Lightweight wooden cubes (20 mm per side)
* **Robot dimensions:** Maximum allowed size = 226 × 262 × 150 mm. Actual robot = 176 × 232 × 79.5 mm. Plow may extend maximum 50 mm width, 30 mm length
* **Starting position:** Robot starts from a corner aligned with one edge of the perimeter
* **Maximum speed:** 30 cm/s
* **Maximum operation time:** 5 minutes

---

## Penalties

* Exceeding robot size: -20 cubes per 1 cm in each direction
* Minor hit to obstacle (no movement): -5 cubes
* Strong hit to obstacle (moves obstacle): -10 cubes
* Wheels outside boundary (>5 cm): -5 cubes
* Manual touch/adjustment: -10 cubes
* Exceeding speed limit: -10 cubes (one-time)

---
Repository Links

[Testing/Components/Encoders](Testing/Components/Encoders) -Includes encoder feedback testing for validating motor rotation, position tracking, and speed measurement accuracy.

[Testing/Components/IRSensor](Testing/Components/IRsensor) - Contains unit tests for IR sensors used in short-range obstacle detection and surface reflection calibration.

[Testing/Components/UltrasonicSensors](Testing/Components/UltrasonicSensors)- Includes ultrasonic sensor tests to evaluate distance measurement accuracy and consistency under different environmental conditions.

[Testing/Components/Watchdog](Testing/Components/Watchdog) - Holds tests for watchdog timer configuration, ensuring system recovery and fault tolerance during unexpected hangs or crashes.

[Testing/Components/LineSensor](Testing/Components/LineSensor) – Includes test scripts, calibration routines, and data logs for the line sensor module. This folder focuses on reliable line detection and tuning for boundary following.

[Testing/Components/Motors](Testing/Components/Motors) – Contains motor control tests, speed regulation, and PID tuning data. Used to verify directional control and power management.

[Testing/Integration](Testing/Integration) – Holds incremental integration tests combining multiple modules, such as Motors + IMU, Line Sensor integration, and final full-system evaluation.


These folders are designed to support modular development, allowing each component to be validated independently before system-wide integration.

## Development Approach

* **Labs 4-5:** Project design management and proposal
* **Labs 6-10:** Engineering development and integration

  * 3 labs: Component development with robust, independent function handlers
  * 2 labs: System integration and testing
* **Lab 11:** Demonstration and evaluation (no development)

### Component Development

* Each team member assigned unique weekly tasks for unit testing
* At least 12 independent unit activities developed for a 4-member team
* Clear, measurable success criteria and error handling for each function

### System Integration

* Minimum 4 integration levels:

  1. Motors + IMU
  2. Add line sensors
  3. Add emergency stop obstacle detection
  4. Add variable range obstacle detection
* Sequential testing after each addition to ensure robust performance

---

## Team & Collaboration

* Development managed using **GitHub Classroom**: [SYSC 4805 GitHub](https://classroom.github.com/a/X3ex-_Lq)
* Teams assign activities weekly with measurable results reported to the team and TA
* Distributed version control ensures modular, collaborative development

---

## Technologies & Tools

* Embedded control for autonomous navigation
* Sensors: Line sensors, IMU, obstacle detection
* Custom robotic plow design (optional)
* GitHub for version control and project management

---

## Demo Evaluation

* Robots evaluated based on the number of snow cubes cleared
* Order of evaluation is randomized during Lab 11
* Penalties applied as specified in the project guidelines

---

## Contributing

Contributions must follow the modular development guidelines:

* Create independent unit functions with clear success criteria
* Submit tested sensor and actuator handlers to GitHub
* Sequential system integration with performance testing

