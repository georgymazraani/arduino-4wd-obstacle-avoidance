# MARCAB Obstacle-Avoidance Robot — Arduino UNO

A semi-autonomous 4WD mobile robot built with an **Arduino UNO**, **L298N motor driver**, ultrasonic distance sensors, rear IR proximity sensors, and a servo-mounted scanning ultrasonic sensor. The robot cruises forward, detects obstacles, performs side nudges, scans left/right for open space, pivots toward the clearer path, and reverses safely in tight corridor situations.

> **Academic context:** CPEN305 — Microcontrollers Lab, Faculty of Engineering, University of Balamand, Spring 2025–2026.  
> **Team:**   Georgy Al Mazraani · Fatima Youssef · Yehya Alyoussef

---

## Features

- Arduino UNO firmware for a 4WD autonomous obstacle-avoidance robot
- L298N-based differential drive control with PWM speed tuning
- Four HC-SR04 ultrasonic sensors:
  - servo-mounted front scanning sensor
  - fixed front-left sensor
  - fixed front-right sensor
  - fixed rear sensor
- Two rear IR proximity sensors for close-range reverse safety
- SG90 servo scanning head for left/right path comparison
- Multi-sensor obstacle detection to reduce blind spots
- Side-nudge behavior for wall-following corrections without fully stopping
- Closed-loop pivot-until-clear behavior instead of fixed blind turns
- Corridor escape routine using rear sensing and short steering correction
- Watchdog timer recovery using `avr/wdt.h`
- Serial boot diagnostics for sensor and wiring verification

---

## Hardware Overview

### Main Components

| Component | Quantity | Purpose |
|---|---:|---|
| Arduino UNO | 1 | Main controller running the robot firmware |
| L298N Dual H-Bridge Motor Driver | 1 | Drives the left and right motor pairs |
| DC Gear Motors | 4 | 4WD propulsion |
| 4WD Acrylic Chassis | 1 | Mechanical base for motors, sensors, and electronics |
| SG90 Micro Servo | 1 | Rotates the scanning ultrasonic sensor |
| HC-SR04 Ultrasonic Sensors | 4 | Front, corner, and rear distance sensing |
| IR Proximity Sensors | 2 | Rear close-range safety detection |
| Li-ion Battery Pack | 1 | Powers motors, driver, and servo rail |
| Jumper Wires / Breadboard | As needed | Prototyping and interconnection |

---

## Sensor Layout

The robot uses multiple sensors to improve environmental awareness and reduce the blind spots caused by a single forward-facing ultrasonic sensor.

| Sensor | Position | Role |
|---|---|---|
| Servo-mounted HC-SR04 | Front-center, on SG90 servo | Main scanning sensor for forward, left, and right distance checks |
| Front-left HC-SR04 | Front-left corner | Detects angled walls and left-side close obstacles |
| Front-right HC-SR04 | Front-right corner | Detects angled walls and right-side close obstacles |
| Rear HC-SR04 | Rear-center | Checks reverse safety distance |
| Rear-left IR | Rear-left corner | Near-touch detection while reversing |
| Rear-right IR | Rear-right corner | Near-touch detection while reversing |

The fixed corner ultrasonics provide fast side awareness every loop, while the servo-mounted sensor is used for slower but wider left/right scanning during avoidance.

---

## Pin Map

### Motor Driver Pins

| Arduino Pin | Signal | Function |
|---|---|---|
| D5 | `ENA` | PWM speed control for left motor pair |
| D6 | `ENB` | PWM speed control for right motor pair |
| D7 | `IN1` | Left motor direction bit 1 |
| D8 | `IN2` | Left motor direction bit 2 |
| D9 | `IN3` | Right motor direction bit 1 |
| D10 | `IN4` | Right motor direction bit 2 |

### Sensor and Servo Pins

| Arduino Pin | Signal | Function |
|---|---|---|
| D11 | `SCAN_TRIG` | Trigger pin for servo-mounted ultrasonic |
| D12 | `SCAN_ECHO` | Echo pin for servo-mounted ultrasonic |
| A2 | `FL_TRIG` | Trigger pin for front-left ultrasonic |
| A3 | `FL_ECHO` | Echo pin for front-left ultrasonic |
| D2 | `FR_TRIG` | Trigger pin for front-right ultrasonic |
| D4 | `FR_ECHO` | Echo pin for front-right ultrasonic |
| A0 | `BACK_TRIG` | Trigger pin for rear ultrasonic |
| A1 | `BACK_ECHO` | Echo pin for rear ultrasonic |
| A4 | `IR_BL` | Rear-left IR proximity input |
| A5 | `IR_BR` | Rear-right IR proximity input |
| D3 | `SERVO_PIN` | SG90 servo control signal |

> Analog pins A0–A5 are used as digital I/O pins because the Arduino UNO digital pin budget is mostly consumed by the motor driver, servo, front sensors, and USB serial interface.

---

## Firmware Behavior

The firmware continuously reads the front sensors, decides whether the path is clear, and selects one of the following behaviors.

### 1. Cruise Mode

The robot drives forward at `CRUISE_SPEED` while no obstacle is detected.

Trigger conditions for normal cruise:

- top sensor is clear
- front-left sensor is clear
- front-right sensor is clear

### 2. Side Nudge Mode

If only one front-corner sensor detects a nearby wall or object, the robot does not fully stop. Instead, it applies asymmetric PWM to gently drift away from the blocked side.

Example:

- left side too close → nudge right
- right side too close → nudge left

This behavior improves movement in narrow corridors and reduces unnecessary full avoidance maneuvers.

### 3. Avoidance Mode

The robot enters avoidance when:

- top sensor detects an obstacle within the danger range
- a front-corner sensor detects an emergency close obstacle
- both corner sensors detect a warning distance

Avoidance sequence:

1. Stop motors.
2. Re-check the trigger to filter noisy readings.
3. Sweep the servo-mounted sensor right and left.
4. Compare available space.
5. Detect whether the robot is in a tight corridor.
6. Pivot toward the clearer side, or reverse safely if both sides are blocked.

### 4. Corridor Escape

If both sides are too tight, the robot checks the rear sensor and IR modules. If the rear path is safe, it reverses for a limited time, then performs a short steering correction to escape the tight area.

### 5. Safe Reverse

Reverse movement is protected using:

- rear ultrasonic distance threshold
- rear-left IR sensor
- rear-right IR sensor
- repeated blocked-read confirmation to reduce false triggers

If the rear becomes blocked, the robot stops reversing immediately.

---

## Tunable Parameters

The main behavior can be adjusted directly from the constants near the top of `Src.ino`.

### Speed Parameters

| Constant | Default | Meaning |
|---|---:|---|
| `CRUISE_SPEED` | 130 | Forward driving PWM speed |
| `TURN_SPEED` | 150 | Pivoting speed |
| `REVERSE_SPEED` | 130 | Reverse speed |
| `SIDE_NUDGE_FAST_SPEED` | 125 | Faster wheel speed during side nudge |
| `SIDE_NUDGE_SLOW_SPEED` | 85 | Slower wheel speed during side nudge |

### Distance Thresholds

| Constant | Default | Meaning |
|---|---:|---|
| `TOP_OBSTACLE_DISTANCE` | 22 cm | Main front obstacle trigger |
| `FRONT_STOP_DISTANCE` | 10 cm | Emergency front-corner trigger |
| `FRONT_SIDE_WARN_DISTANCE` | 16 cm | Side-warning nudge threshold |
| `SIDE_CLEAR_DISTANCE` | 30 cm | Minimum distance considered clear during scanning |
| `CORRIDOR_SIDE_DISTANCE` | 22 cm | Threshold for detecting tight corridors |
| `SIDE_WIDE_OPEN` | 150 cm | Phantom-trigger filtering threshold |
| `REAR_SAFE_DISTANCE` | 15 cm | Minimum safe rear distance while reversing |
| `MIN_VALID_CM` | 2 cm | Ultrasonic glitch filter threshold |

### Servo Parameters

| Constant | Default | Meaning |
|---|---:|---|
| `SERVO_CENTER` | 90° | Forward-facing servo angle |
| `SERVO_LEFT` | 180° | Left scan angle |
| `SERVO_RIGHT` | 0° | Right scan angle |
| `SERVO_STEP_DELAY_MS` | 15 ms | Delay between servo steps |
| `SERVO_SETTLE_MS` | 180 ms | Delay after moving before reading distance |

### Timing and Safety Parameters

| Constant | Default | Meaning |
|---|---:|---|
| `TURN_90_MS` | 400 ms | Maximum pivot duration |
| `MIN_PIVOT_MS` | 180 ms | Minimum committed pivot time |
| `REVERSE_MS` | 600 ms | Reverse duration in corridor escape |
| `CORRIDOR_ESCAPE_TURN_MS` | 220 ms | Short turn after reversing |
| `LOOP_DELAY_MS` | 10 ms | Main control-loop delay |
| `INTER_PING_GAP_MS` | 40 ms | Quiet gap between ultrasonic pings |
| `PING_TIMEOUT_US` | 6000 µs | Maximum echo wait time |
| `NO_ECHO_NOTICE_THRESHOLD` | 30 loops | Diagnostic threshold for repeated no-echo readings |

---

## Software Structure

The Arduino sketch is organized into functional blocks:

| Section | Purpose |
|---|---|
| Pin definitions | Maps motor driver, sensors, IR modules, and servo to Arduino pins |
| Tunable parameters | Centralized speed, distance, servo, and timing constants |
| Motor helpers | Forward, reverse, pivot, skew-drive, and stop functions |
| Ultrasonic helpers | Trigger/echo distance measurement and distance validation |
| Servo helpers | Smooth head movement and repeated scanning measurements |
| IR helpers | Rear obstacle detection |
| Avoidance primitives | Safe reverse, timed pivot, and pivot-until-clear |
| `avoidObstacle()` | Main obstacle verification, scan, corridor, and pivot logic |
| `setup()` | Pin initialization, sensor diagnostics, serial setup, watchdog setup |
| `loop()` | Main sensing and decision cycle |

---

## Main Functions

| Function | Role |
|---|---|
| `driveForward()` | Drives both motor pairs forward |
| `driveForwardSkew()` | Applies asymmetric speed for side nudging |
| `driveBackward()` | Drives both motor pairs backward |
| `pivotLeft()` / `pivotRight()` | Rotates the robot in place |
| `stopMotors()` | Stops all motor outputs |
| `pingDistanceCm()` | Measures distance using an HC-SR04 sensor |
| `lookAndMeasure()` | Moves servo head and takes repeated distance readings |
| `safeReverse()` | Reverses while monitoring rear sensors |
| `pivotUntilClear()` | Pivots until the top sensor detects a clear path |
| `avoidObstacle()` | Full obstacle-avoidance decision routine |

---

## Getting Started

### Requirements

- Arduino IDE
- Arduino UNO board
- USB cable for programming
- LAFVIN-style 4WD chassis or equivalent
- External battery rail for motors and servo
- Built-in Arduino `Servo` library

### Upload Steps

1. Open `Src.ino` in the Arduino IDE.
2. Select the correct board:

   ```text
   Tools → Board → Arduino UNO
   ```

3. Select the correct serial port:

   ```text
   Tools → Port → your Arduino port
   ```

4. Upload the sketch.
5. Open the Serial Monitor at:

   ```text
   115200 baud
   ```

6. Check the boot diagnostics for the initial readings of:
   - top ultrasonic
   - front-left ultrasonic
   - front-right ultrasonic
   - rear ultrasonic
   - rear-left IR
   - rear-right IR

---

## Repository Contents

```text
├── README.md
└── Src.ino
```

---

## Notes

- The SG90 servo should be powered from the battery rail, not directly from the Arduino UNO 5V pin.
- Ultrasonic sensors are separated by an inter-ping delay to reduce cross-talk.
- No-echo ultrasonic readings are treated as open space during driving.
- The watchdog timer reboots the Arduino if the firmware hangs for more than 2 seconds.
- The robot behavior can be tuned by modifying the constants at the top of `Src.ino`.

---

## Limitations

- HC-SR04 sensors may miss angled surfaces because ultrasonic reflections can bounce away from the receiver.
- The robot does not perform mapping or localization.
- The avoidance strategy is reactive and sensor-threshold-based, not path-planning-based.
- The L298N motor driver has voltage losses and is less efficient than modern motor drivers.
- Servo movement introduces delay during left/right scanning.

---

## Authors

Developed by **Georgy Al Mazraani**, **Fatima Youssef**, and **Yehya Alyoussef** for the CPEN305 Microcontrollers Lab at the University of Balamand.
