# Solo Final Project: Stabilizing Gimbal

## The project

Build a gimbal that keeps a small platform level on **one axis** while you tilt the base, and use a joystick to adjust the angle it holds. Stabilizing a second axis is optional and not graded.

## Parts (order right away so they arrive in time)

- **Pan-tilt kit with 2 micro servos** (assembled; only one servo is required), ~$14: https://www.amazon.com/Mini-Pan-Tilt-Camera-Platform-Anti-Vibration/dp/B0DG8QCP58/
- **Dual-axis joystick module** (6-pack, so you can split it with others), ~$10: https://www.amazon.com/MTDELE-Dual-axis-Controller-Compatible-Raspberry/dp/B0F27S3MVC/
- **4xAA battery holder** for servo power (3-pack), ~$7: https://www.amazon.com/LAMPVPATH-Battery-Connector-Plastic-Housing/dp/B01MAXT00Q/
- **BMI160 IMU:** you already have it from Lab 4.

You'll also need 4 AA batteries and jumper wires. Prices may change.

## Required software structure

Your application must use these three FreeRTOS tasks, plus a heartbeat LED:

1. **Sensor task:** reads the BMI160 accelerometer and gyroscope at about 100 Hz and computes the tilt angle (roll or pitch) for the axis you stabilize, using a complementary filter.
2. **Input task:** reads the joystick (ADC) and turns it into a target-angle offset for that axis.
3. **Actuator task:** combines the measured angle and the target offset, and drives the servo.

The sensor task and the input task each send their data to the actuator task through a FreeRTOS primitive (a queue, task notification, etc.). No unprotected global variables.

## BMI160 driver

Your Lab 4 driver reads the accelerometer. **Extend it to also read the gyroscope.** Both must work through the driver, written against the class interfaces with no register access inside the driver.

## Technical notes

- **Stabilize roll or pitch, not yaw.** Mount the pan-tilt kit on its side so the servo you use tilts the platform. As sold, the bottom servo pans around the vertical axis (yaw), which the accelerometer can't measure, so it would drift.
- **Put the IMU on the base or handle, not on the moving platform.** Measure how the base is tilted and turn the servo the opposite way. This avoids feedback-loop oscillation.
- **Complementary filter**, run at about 100 Hz:
  `angle = 0.98 * (angle + gyro_rate * dt) + 0.02 * accel_angle`
- **Power the joystick from 3.3V, not 5V.** It's two potentiometers, so it works at 3.3V and keeps the ADC within range.
- **Servos get their own battery power, never the LaunchPad's pins.** Connect the battery ground to the LaunchPad ground.
- Keep the platform's load light. The micro servos can't hold a phone.

## Deadlines

- **Proposal Confirmation:** reply to this message by **Tue Nov 24** confirming that you'll do this project, that you've ordered the parts, and which demo day you want: **Wednesday, Dec 2** or **Thursday, Dec 3**.
- **Demo:** a private demo with me (about 15 minutes) on the day you choose, after that day's class presentations. A backup video of it working is recommended as a fallback.

## Grading (100 points)

### Proposal (5)

- **Proposal (5):** reply by Tue Nov 24 confirming the project, that parts are ordered, and your demo day.
  - 0: no reply

### Slides (25), presented at your demo

- **Overview (4):** what the project does and how you approached it.
  - 2: unclear or incomplete
  - 0: missing
- **Wiring diagram and parts list (5):** a clear diagram of every connection, including the separate servo power and shared ground.
  - 2: unclear or incomplete
  - 0: missing
- **Tasks (4):** the sensor, input, and actuator tasks and what each does, with names that match the code.
  - 2: unclear or incomplete
  - 0: missing
- **Task communication (4):** how data flows from the sensor and input tasks to the actuator task.
  - 2: unclear or incomplete
  - 0: missing
- **Drivers (4):** the drivers used and written (BMI160, servo, joystick).
  - 2: unclear or incomplete
  - 0: missing
- **Logic analyzer capture (4):** one capture of your I2C traffic with the BMI160, explained.
  - 2: present but not explained
  - 0: missing

### Code, checked against your slides (25)

- **Concurrency (10):** sensor, input, and actuator tasks communicating through FreeRTOS primitives, plus a heartbeat LED, matching your diagram.
  - 5: only two of the three tasks, data shared through unprotected globals, or code doesn't match the diagram
  - 0: single task or superloop
- **Portable drivers (10):** a BMI160 driver with accelerometer **and** gyroscope, plus a servo driver, written against the class interfaces with no register access.
  - 5: the BMI160 driver is accelerometer-only, only one portable driver, or register access leaks into a driver
  - 0: no portable drivers
- **Code organization (5):** drivers, tasks, and application in separate modules with clear names.
  - 2: works but tangled

### Functioning demonstration (45)

- **Stabilization (25):** the platform stays level on one axis while the base tilts, using the complementary filter.
  - 15: one axis using the accelerometer only
  - 0: doesn't stabilize
- **Joystick control (10):** the joystick shifts the target angle on that axis in real time.
  - 5: noticeably laggy
  - 0: no joystick control
- **Standalone boot (5):** runs from power-on with no debugger attached.
  - 0: needs the debugger or a reflash
- **Reliability (5):** runs through a 2–3 minute demo without a reset.
  - 2: needs one reset
  - 0: can't complete the demo

A demo shown only by backup video earns half credit on Stabilization and Joystick control.
