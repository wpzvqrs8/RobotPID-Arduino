# RobotPID - Flexible Arduino PID Controller Library

A lightweight, high-performance, general-purpose PID controller library designed specifically for mobile robotics, motor velocity/position control, and sensor feedback loops on Arduino platforms.

---

## 🌟 Features

- **Anti-Windup Protection**: Clamps integrator accumulation to prevent overshoot.
- **Derivative Kick Mitigation**: Computes derivative on process variable (PV) measurement rather than setpoint error.
- **Output Limits & Deadband Clamping**: Customizable minimum/maximum output thresholds and deadband compensation.
- **Direction Inversion**: Built-in `inverted` flag for simple reversing without re-wiring.
- **Microsecond Precision**: Uses `micros()` timing for accurate loop intervals across varying execution speeds.
- **Low-Memory Footprint**: Pure C++ implementation with zero external dependencies.

---

## 📁 Repository & Arduino Library Structure

```text
RobotPID/
├── RobotPID.h
├── RobotPID.cpp
├── library.properties
├── README.md
└── examples/
    └── RobotPID_VelocityControl/
        └── RobotPID_VelocityControl.ino
```

---

## 📦 Installation in Arduino IDE

### Method 1: Install via ZIP File (Recommended)
1. Download this repository as a `.ZIP` file from GitHub (`Code -> Download ZIP`).
2. Open **Arduino IDE**.
3. Go to **Sketch** -> **Include Library** -> **Add .ZIP Library...**
4. Select the downloaded `.zip` file.
5. The library is now installed! You can verify by opening **File** -> **Examples** -> **RobotPID** -> **RobotPID_VelocityControl**.

### Method 2: Manual Installation
1. Extract the `.zip` archive.
2. Move the extracted `RobotPID` directory into your Arduino libraries folder:
   - **Windows**: `Documents/Arduino/libraries/`
   - **macOS**: `Documents/Arduino/libraries/`
   - **Linux**: `~/Arduino/libraries/`
3. Restart the Arduino IDE.

---

## ⚡ Quick Start Example

```cpp
#include <RobotPID.h>

// Instantiate PID Controller
RobotPID pid;

void setup() {
    Serial.begin(115200);

    // Set Gains: Kp = 2.5, Ki = 0.5, Kd = 0.05
    pid.setGains(2.5, 0.5, 0.05);

    // Set Limits: Min Output = -255, Max Output = 255
    pid.setOutputLimits(-255, 255);

    // Set Target Setpoint
    pid.setSetpoint(100.0); // e.g. Target RPM / Encoder Ticks per second
}

void loop() {
    // Read your sensor / encoder measurement
    double currentMeasurement = 85.0; // Example current value

    // Compute PID Output
    double output = pid.compute(currentMeasurement);

    // Apply Output to Actuator / Motor
    Serial.print("Output: ");
    Serial.println(output);

    delay(10);
}
```

---

## 🛠️ API Reference

### Configuration & Controls
- `RobotPID()`: Constructor.
- `void setGains(double kp, double ki, double kd)`: Set PID gain coefficients.
- `void setOutputLimits(double minOut, double maxOut)`: Clamp output between min and max.
- `void setSetpoint(double target)`: Set the target setpoint.
- `void setInverted(bool inverted)`: Invert output direction.
- `void setDeadband(double deadband)`: Set deadband compensation threshold.
- `void reset()`: Clear stored integral error and last measurement state.
- `double compute(double currentMeasurement)`: Execute the PID calculation loop.

---

## 📜 License

MIT License. Free to use in educational, commercial, and personal robotics projects.
