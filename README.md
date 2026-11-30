# Self-Balancing Robot Using Arduino Nano, MPU6050 and DRV8833

## 1. Project Overview

The Self-Balancing Robot is a two-wheeled robotic system designed to maintain an upright position without external support.

The robot uses an MPU6050 motion sensor to continuously measure its tilt and angular movement. An Arduino Nano processes the sensor readings and calculates the necessary motor corrections using a PID (Proportional-Integral-Derivative) control algorithm.

The Arduino sends control signals to a DRV8833 dual H-bridge motor driver, which controls the direction and speed of the two DC gear motors.

When the robot begins to tilt forward or backward, the motors move the wheels in the appropriate direction to bring the robot back toward its upright position.

The project demonstrates the practical application of embedded systems, sensor integration, motor control, feedback systems, and control engineering.

## 2. Project Objectives

The primary objectives of this project are to:

- Design and construct a two-wheeled self-balancing robot.
- Integrate an MPU6050 sensor to measure the robot's orientation and movement.
- Use an Arduino Nano as the central processing and control unit.
- Implement PID control for real-time balancing corrections.
- Control two DC gear motors independently using the DRV8833 motor driver.
- Synchronize motor responses to maintain stability.
- Understand feedback control systems and their application in robotics.
- Develop an understanding of embedded programming and hardware-software integration.

## 3. Hardware Components

| Component | Quantity | Function |
|---|---:|---|
| Arduino Nano | 1 | Main microcontroller responsible for processing sensor data and controlling the motors. |
| MPU6050 (GY-521) | 1 | Measures acceleration and angular velocity to estimate the robot's tilt. |
| DRV8833 Red Motor Driver | 1 | Controls the direction and speed of the two DC motors. |
| DC Gear Motors | 2 | Drive the wheels and provide movement for balancing. |
| Robot Wheels | 2 | Provide traction and movement. |
| Robot Chassis | 1 | Supports and holds the electronic and mechanical components. |
| Jumper Wires | As required | Establish electrical connections between components. |
| Motor Power Supply | 1 | Supplies the electrical power required by the motors. |
| USB Cable | 1 | Connects the Arduino Nano to a computer for programming and serial monitoring. |

## 4. Software Requirements

The project uses the following software and development tools:

- Arduino IDE: Used to write, compile, and upload programs to the Arduino Nano.
- C/C++: Programming language used to implement the robot's control logic.
- Wire Library: Provides I2C communication between the Arduino and MPU6050.
- MPU6050_light Library: Used to communicate with the MPU6050 and obtain orientation angles.
- PID Control Algorithm: Calculates the motor corrections required to maintain balance.
- Serial Monitor: Used for debugging, sensor readings, and observing PID output.

### Required Arduino Library

Install the following library through Arduino IDE Library Manager:

**MPU6050_light by rfetick**

The PID calculation can be implemented directly in the Arduino program, so an additional PID library is not mandatory.

The `PID_v1.h`, `I2Cdev.h`, and `MPU6050_6Axis_MotionApps20.h` libraries are not required when using the MPU6050_light implementation.

## 5. System Architecture

The robot operates through a continuous feedback control system.

The overall architecture is:

```text
             ROBOT MOVEMENT
                    |
                    v
              MPU6050 SENSOR
                    |
                    v
           ANGLE MEASUREMENT
                    |
                    v
              ARDUINO NANO
                    |
                    v
              PID CONTROL
                    |
                    v
             MOTOR COMMANDS
                    |
                    v
            DRV8833 DRIVER
                 /     \
                /       \
               v         v
           MOTOR A     MOTOR B
               |         |
               v         v
            WHEEL A   WHEEL B
                \       /
                 \     /
              ROBOT MOVEMENT
                    |
                    v
             FEEDBACK LOOP
```

The feedback loop continuously measures the robot's orientation and adjusts the motor response.

## 6. Working Principle

The robot operates using the principle of dynamic balance.

Unlike a conventional four-wheeled robot, a two-wheeled self-balancing robot must continuously adjust its wheel positions to keep its centre of mass above its support point.

The working process involves the following stages:

### Stage 1: Motion Detection

The MPU6050 detects the robot's movement and orientation using its accelerometer and gyroscope.

The accelerometer measures acceleration along three axes, while the gyroscope measures angular velocity around three axes.

The MPU6050_light library processes these readings to provide angle measurements.

For this particular robot's sensor mounting, the Y-axis is used for forward and backward tilt detection.

```cpp
double angle = mpu.getAngleY();
```

### Stage 2: Data Processing

The Arduino Nano receives the angle measurement from the MPU6050.

It compares the measured angle with the desired balance angle.

For example:

- Approximately 0 degrees: Robot is near its target upright position.
- Positive angle: Robot is tilted in one direction.
- Negative angle: Robot is tilted in the opposite direction.

The actual positive and negative directions depend on the sensor's mounting orientation.

### Stage 3: PID Control

The Arduino calculates the correction required using the PID algorithm.

PID consists of three control terms:

**Proportional (P)**

The proportional component responds to the current difference between the target angle and the measured angle.

A larger tilt generally produces a stronger correction.

**Integral (I)**

The integral component accumulates the error over time and helps correct persistent deviations.

**Derivative (D)**

The derivative component responds to how quickly the error changes, helping reduce oscillations and improve stability.

The PID equation is:

```text
Output = Kp × Error
       + Ki × Integral
       + Kd × Derivative
```

Where:

- Kp = Proportional gain
- Ki = Integral gain
- Kd = Derivative gain
- Error = Target angle - Measured angle

### Stage 4: Motor Control

The Arduino sends the calculated motor commands to the DRV8833 motor driver.

The driver controls the two DC gear motors.

The motors move the wheels in the direction required to bring the robot back toward its balance point.

### Stage 5: Continuous Feedback

The MPU6050 measures the robot's new orientation after the motors respond.

The Arduino repeats the calculation and adjusts the motor output.

This process continues continuously while the robot is operating.

## 7. Hardware Connections

### A. MPU6050 to Arduino Nano

| MPU6050 Pin | Arduino Nano Pin |
|---|---|
| VCC | 5V (subject to module specifications) |
| GND | GND |
| SDA | A4 |
| SCL | A5 |

Communication takes place through the I2C protocol.

### B. DRV8833 Motor Driver

The DRV8833 controls two motors through two H-bridge output channels.

| DRV8833 Pin | Function |
|---|---|
| AIN1 | Motor A input 1 |
| AIN2 | Motor A input 2 |
| BIN1 | Motor B input 1 |
| BIN2 | Motor B input 2 |
| AOUT1 / AOUT2 | Motor A output |
| BOUT1 / BOUT2 | Motor B output |
| VM | Motor power supply |
| GND | Common ground |
| SLEEP / SLP (if available) | Driver enable control |

**Important:** The exact Arduino pin assignments must be confirmed against the actual red DRV8833 module and its wiring. Do not assume the earlier TB6612FNG pin mapping is automatically the correct DRV8833 configuration.

The motor supply must meet the motor and driver voltage/current requirements. USB power alone is generally not suitable for powering the motors.

The Arduino and motor driver must share a common ground.

## 8. Control Algorithm

The balancing controller follows this general algorithm:

```text
START
  |
  v
Initialize Arduino
  |
  v
Initialize MPU6050
  |
  v
Check Sensor Connection
  |
  v
Calibrate MPU6050
  |
  v
Set PID Parameters
  |
  v
Read Robot Angle
  |
  v
Calculate Error
  |
  v
Calculate PID Output
  |
  v
Check Safety Conditions
  |
  v
Control Motor Direction and Speed
  |
  v
Read New Sensor Angle
  |
  v
REPEAT
```

The program should stop the motors when the robot exceeds a predefined safe tilt angle.

Additional protections should include motor output limits and integral windup prevention.

## 9. Development and Testing Stages

The robot should be developed and tested in stages rather than attempting to implement every function simultaneously.

### Stage 1: Arduino Setup

- Configure the Arduino Nano.
- Confirm the correct COM port.
- Test USB communication.
- Upload a basic LED blinking program.

### Stage 2: MPU6050 Testing

- Connect the MPU6050.
- Install the MPU6050_light library.
- Verify I2C communication.
- Read the X, Y and Z angles.
- Identify the correct forward/backward balancing axis.

The Y-axis was identified as the relevant balancing axis in this project's current sensor mounting.

### Stage 3: Motor Driver Testing

- Connect the DRV8833.
- Test Motor A independently.
- Test Motor B independently.
- Verify forward and backward rotation.
- Confirm both motors move the robot in the same physical direction.

### Stage 4: Motor Synchronization

- Test both motors together.
- Verify that neither motor fights the other.
- Check that both wheels respond consistently to forward and backward commands.

### Stage 5: Tilt Response Testing

- Integrate the MPU6050 and motors.
- Test the response to forward and backward tilting.
- Confirm that the motors move to correct the tilt rather than increase it.

### Stage 6: PID Implementation

- Implement the PID control algorithm.
- Establish an appropriate target balance angle.
- Introduce proportional control.
- Add derivative control.
- Introduce integral control when necessary.
- Tune the parameters through controlled testing.

### Stage 7: Stability Testing

- Test with the wheels raised.
- Hold the robot securely during initial ground tests.
- Observe its balancing response.
- Adjust PID parameters.
- Test its ability to recover from small disturbances.

## 10. PID Parameter Tuning

The performance of the robot depends significantly on PID tuning.

The three parameters determine how the robot responds to changes in its orientation.

| Parameter | Purpose | Effect of excessive tuning |
|---|---|---|
| Kp | Determines correction strength based on current tilt. | Can cause aggressive movement and oscillation. |
| Ki | Corrects persistent balance errors. | Can cause integral windup and instability. |
| Kd | Responds to changes in the error. | Can amplify sensor noise and cause erratic corrections. |

The parameters must be tuned experimentally according to the robot's weight, centre of mass, motor characteristics, wheel size, and power supply.

There is no universal PID configuration that guarantees stability for every robot.

## 11. Challenges Encountered

During development, several technical challenges were identified:

1. **Arduino Upload Communication:** The Nano initially experienced programmer synchronization errors, requiring investigation of the COM port, bootloader settings, USB connection, and serial communication.

2. **MPU6050 Axis Selection:** The initial X-axis measurement detected sideways movement rather than the desired forward/backward tilt. The Y-axis was subsequently identified as the appropriate axis.

3. **Motor Direction:** The motors initially responded in the wrong physical direction when the robot was tilted. The motor correction logic needed to be reversed.

4. **Motor Synchronization:** Both motors needed to rotate in compatible physical directions to avoid fighting each other.

5. **Motor Speed Control:** Excessive motor response required adjustment of PWM limits and PID parameters.

6. **Library Compatibility:** Different balancing code examples referenced PID_v1, I2Cdev, and other MPU6050 libraries. The project uses MPU6050_light for its current sensor implementation, avoiding unnecessary library dependencies.

7. **Power Requirements:** The Arduino's USB connection can power the microcontroller during programming and sensor testing, but a suitable motor power supply is needed for reliable motor operation.

## 12. Safety Considerations

- Do not connect motors directly to Arduino output pins.
- Use a motor supply compatible with the DRV8833 and DC motors.
- Ensure the Arduino and motor driver share a common ground.
- Keep the wheels raised during initial motor direction tests.
- Keep hands and loose wires away from rotating wheels.
- Implement a fall-angle cutoff in the balancing program.
- Disconnect power before changing motor wiring.
- Do not allow the robot to operate unattended during testing.

## 13. Expected Project Outcome

The expected outcome is a functional two-wheeled robot capable of maintaining an upright position through continuous sensor feedback and motor adjustments.

The robot should:

- Detect forward and backward tilting.
- Calculate the necessary balancing correction.
- Adjust motor direction and speed.
- Recover from small disturbances.
- Maintain an approximately upright position when properly tuned.

Actual performance depends on the mechanical construction, motor characteristics, power supply, sensor calibration, and PID tuning.

## 14. Future Improvements

Potential improvements include:

- Implementing an MPU6050 sensor fusion filter for improved angle estimation.
- Adding Bluetooth or wireless control.
- Developing a mobile application for monitoring robot orientation.
- Adding a battery voltage monitoring system.
- Implementing automatic balance-angle calibration.
- Adding a remote emergency stop.
- Improving PID tuning through automated optimization.
- Adding obstacle detection.
- Implementing data logging for performance analysis.

## 15. Technologies Used

| Technology | Application |
|---|---|
| Arduino Nano | Embedded processing |
| C/C++ | Firmware development |
| MPU6050 | Motion and orientation sensing |
| I2C | Sensor communication |
| DRV8833 | Dual DC motor control |
| PID | Feedback control |
| PWM | Motor speed regulation |
| Arduino IDE | Development and programming |

## 16. Conclusion

The Self-Balancing Robot project demonstrates how embedded systems, motion sensing, motor control, and feedback algorithms can be integrated to create an autonomous balancing mechanism.

By combining the MPU6050 sensor, Arduino Nano, DRV8833 motor driver, and PID control, the robot can continuously monitor its orientation and make adjustments to maintain its upright position.

Beyond the construction of a functional robot, the project provides practical experience in robotics, embedded programming, control engineering, sensor integration, and hardware-software interaction.

---

**Project Category:** Robotics / Embedded Systems

**Controller:** Arduino Nano

**Motion Sensor:** MPU6050 (GY-521)

**Motor Driver:** DRV8833 Dual H-Bridge

**Actuators:** Two DC Gear Motors

**Control Algorithm:** PID (Proportional-Integral-Derivative)

**Programming Language:** C/C++
