# ROS 2 Jazzy X-Drive Robot Control & Sensor Fusion Architecture Guide

**System Overview:** Hand-driven (teleoperated) 4-wheel omni **X-Drive** mobile robot running on **ROS 2 Jazzy**, fusing **X/Y free-wheel encoders** and a **6-DOF IMU (magnetometer disabled)** via `robot_localization` (EKF) into a **3-PID + Inverse Kinematics (IK)** controller—with **no URDF, RViz, or Nav2** required.

---

## 1. Complete System Architecture & Data Flow

Your ROS 2 Jazzy workspace runs **4 core nodes** + **1 static transform** at **50 Hz**:

```text
[ 1. Hardware / Bridge Node ]
   ├── Publishes /encoder_odom (nav_msgs/Odometry: offset-corrected Vx, Vy)
   ├── Publishes /imu/data     (sensor_msgs/Imu: Gyro Z angular_velocity)
   └── Subscribes /wheel_speeds (4 motor commands: W1, W2, W3, W4)
                │
                ▼
[ 2. EKF Node (robot_localization) ] + [ static_transform_publisher (base_link -> imu_link) ]
   └── Fuses /encoder_odom + /imu/data
   └── Publishes /odometry/filtered (nav_msgs/Odometry: X, Y, Yaw, Vx, Vy, Omega)
                │
                ▼
[ 3. Joy Node (ros-jazzy-joy) ] ──► Publishes /joy (sensor_msgs/Joy)
                │                                │
                └───────────────┬────────────────┘
                                ▼
[ 4. X-Drive 3-PID + IK Controller Node ]
   ├── Reads /joy (Left stick: 8 directions; Right stick: CW/CCW spin)
   ├── Reads /odometry/filtered (Actual Vx, Vy, Yaw, Omega, X, Y)
   ├── Applies 3-PID Trust Hierarchy & Joystick Override Logic
   ├── Runs X-Drive Inverse Kinematics (IK)
   └── Publishes /wheel_speeds [W1, W2, W3, W4]
```

---

## 2. Recommended ROS 2 Workspace & Package Structure

Create a standard Python/CMake package inside `~/ros2_ws/src/xdrive_control/`:

```text
~/ros2_ws/
└── src/
    └── xdrive_control/
        ├── config/
        │   └── ekf.yaml                   # robot_localization EKF parameters & covariance
        ├── launch/
        │   └── robot_bringup.launch.py    # Starts static TF, EKF, joy_node, and controller
        ├── xdrive_control/
        │   ├── __init__.py
        │   ├── hardware_bridge.py         # Reads raw IMU/encoders, applies offsets, sends motor PWM/CAN
        │   └── xdrive_pid_controller.py   # 3-PID trust hierarchy + joystick + X-Drive IK
        ├── package.xml
        └── setup.py
```

### Required ROS 2 Jazzy Packages to Install
```bash
sudo apt update
sudo apt install -y   ros-jazzy-robot-localization   ros-jazzy-tf2-ros   ros-jazzy-joy   python3-transforms3d   python3-serial   python3-numpy
```

---

## 3. Sensor Offsets & Calibration Math

Because your robot spins in place and has an off-center Center of Gravity (CG), sensor mounting offsets **must** be compensated before or during fusion.

### A. Coordinate Convention (ROS REP-103 ENU)
* **`+X`**: Forward
* **`+Y`**: Left
* **`+Z`**: Up
* **`+Yaw` ($\omega_z$)**: Counter-Clockwise (CCW) rotation

### B. IMU Mounting Offset (Handled by TF)
Measure $(x_{	ext{imu}}, y_{	ext{imu}}, z_{	ext{imu}})$ in meters from the geometric center of the robot (`base_link`). Pass this into `static_transform_publisher` in your launch file (replaces a URDF).

### C. X & Y Free-Wheel Encoder Mounting Offsets (Handled in Bridge Math)
When the robot rotates at angular velocity $\omega_z$, off-center free wheels experience tangential velocity. Subtract this lever-arm effect **before** publishing `/encoder_odom`:

1. Measure mounting coordinates from `base_link` in meters:
   * **X-encoder wheel** (measures forward/backward): $(x_{	ext{encX}}, y_{	ext{encX}})$
   * **Y-encoder wheel** (measures left/right): $(x_{	ext{encY}}, y_{	ext{encY}})$
2. Compute raw linear velocity from encoder ticks over $\Delta t$:
   $$V_{x,	ext{raw}} = rac{\Delta 	ext{ticks}_x \cdot (2 \pi R_{	ext{free}})}{	ext{PPR}_x \cdot \Delta t}, \quad V_{y,	ext{raw}} = rac{\Delta 	ext{ticks}_y \cdot (2 \pi R_{	ext{free}})}{	ext{PPR}_y \cdot \Delta t}$$
3. Subtract rotational velocity using IMU Gyro Z ($\omega_z$):
   $$V_{x,	ext{center}} = V_{x,	ext{raw}} + (\omega_z \cdot y_{	ext{encX}})$$
   $$V_{y,	ext{center}} = V_{y,	ext{raw}} - (\omega_z \cdot x_{	ext{encY}})$$

### D. Pre-Flight Sensor Calibration Checklist
1. **Gyro Bias Calibration (At Boot):** Keep the robot completely stationary for 2–3 seconds on startup. Average 200–500 raw `gyro_z` samples and subtract that bias from all future `gyro_z` readings to eliminate static yaw drift.
2. **Sensor Noise Variance ($\mathbf{R}$) Measurement:** While stationary, record 500 samples of `gyro_z` and compute `numpy.var(samples)` to find the exact covariance value for `angular_velocity_covariance[8]`.
3. **Axis Sign Verification:**
   * Push robot **forward** $
ightarrow$ `/encoder_odom` `linear.x > 0`
   * Push robot **left** $
ightarrow$ `/encoder_odom` `linear.y > 0`
   * Spin robot **counter-clockwise** $
ightarrow$ `/imu/data` `angular_velocity.z > 0`
   * Spin robot **in place** $
ightarrow$ offset-corrected `linear.x` and `linear.y` stay near `0.00 m/s`.

---

## 4. EKF Configuration (`config/ekf.yaml`) & Covariance Guide

### Complete `ekf.yaml` (6-DOF IMU + X/Y Free Wheels)
```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 50.0
    sensor_timeout: 0.1
    two_d_mode: true          # Locks Z, roll, and pitch to 0
    publish_tf: true          # Broadcasts odom -> base_link

    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom

    # Sensor 0: X & Y Free-Wheel Encoders (Fuse ONLY vx and vy)
    # Order: [X, Y, Z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]
    odom0: /encoder_odom
    odom0_config: [false, false, false,
                   false, false, false,
                   true,  true,  false,
                   false, false, false,
                   false, false, false]
    odom0_differential: false
    odom0_queue_size: 10

    # Sensor 1: 6-DOF IMU without Magnetometer (Fuse ONLY vyaw / Gyro Z)
    imu0: /imu/data
    imu0_config: [false, false, false,
                  false, false, false,
                  false, false, false,
                  false, false, true,
                  false, false, false]
    imu0_differential: false
    imu0_remove_gravitational_acceleration: true
    imu0_queue_size: 10

    # Process Noise Covariance (Q) - 15x15 Diagonal Matrix
    process_noise_covariance: [0.05, 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.05, 0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.06, 0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.03, 0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.03, 0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.02, 0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.025, 0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.025, 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.04, 0.0,  0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.01, 0.0,  0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.01, 0.0,  0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.02, 0.0,  0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.01, 0.0,  0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.01, 0.0,
                               0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   0.0,   0.0,  0.0,  0.0,  0.0,  0.0,  0.0,  0.015]
```

### Covariance Tuning Rules ($\mathbf{Q}$ vs. $\mathbf{R}$)
* **Never leave fused sensor covariances ($\mathbf{R}$) at `0.0`** (causes numerical instability). Set `/encoder_odom` `twist.covariance[0]` (`vx`) and `[7]` (`vy`) to `0.01`, and `/imu/data` `angular_velocity_covariance[8]` (`vyaw`) to `0.002`.
* **If `/odometry/filtered` lags behind rapid joystick moves:** Increase `vx` (`[6,6]`), `vy` (`[7,7]`), or `vyaw` (`[11,11]`) in `process_noise_covariance` (e.g., `0.025` $
ightarrow$ `0.08`).
* **If `/odometry/filtered` is noisy/jittery:** Decrease those same diagonal elements in `process_noise_covariance` (e.g., `0.025` $
ightarrow$ `0.005`).

---

## 5. Control Strategy: 3-PID Trust Hierarchy & X-Drive IK

### A. Joystick Mapping
* **Left Stick (`joy_x`, `joy_y` in $[-1, 1]$):** Controls all **8 directions** (4 cardinal + 4 diagonal).
  * `Vx_joy = joy_y * MAX_LINEAR_SPEED`
  * `Vy_joy = -joy_x * MAX_LINEAR_SPEED`
* **Right Stick (`joy_rot` in $[-1, 1]$):** Controls **CW / CCW rotation**.
  * `Omega_joy = joy_rot * MAX_ANGULAR_SPEED`

### B. 3-PID Trust Hierarchy & State Switching Rules

| PID Loop | Feedback Source (`/odometry/filtered`) | Trust Level & Authority Cap | When Active vs. Reset |
| :--- | :--- | :--- | :--- |
| **1. Yaw PID ($	heta$)** | Integrated Euler Yaw (from quaternion) | **Highest (100% authority, up to 50–70% max spin)** | **ON** when right stick is released (`abs(joy_rot) < 0.05`) or during a 90° turn button press. **OFF & reset `I=0`** when manually spinning with right stick (`target_yaw = current_yaw`). |
| **2. Forward PID ($V_x$)** | `twist.twist.linear.x` | **Medium (Clamped to $\pm 25\%$ of `MAX_LINEAR_SPEED`)** | **ON** when left stick is active and right stick is idle. **OFF & reset** when both sticks are idle or spinning rapidly. |
| **3. Sideways PID ($V_y$)** | `twist.twist.linear.y` | **Gentle (Clamped to $\pm 15\%$ of `MAX_LINEAR_SPEED`)** | **ON** when left stick is active and right stick is idle. **OFF & reset** when both sticks are idle or spinning rapidly. |

> **Critical Rule for Unbalanced CG:** Keep the **Integral (`Ki`)** term active on all 3 PIDs (with anti-windup clamping). The `Ki` term accumulates the persistent bias caused by the heavy side of the robot and automatically feeds extra power to those motors.

### C. X-Drive Inverse Kinematics (IK) Equations
For 4 omni-wheels mounted at $45^\circ$ angles with wheel radius $R$ and center-to-wheel distance $L$:

```text
   Front-Left (W1) \     / Front-Right (W2)
                    \   /
                     [X]
                    /      Rear-Left (W3)  /     \ Rear-Right (W4)
```

$$W_1 = rac{1}{R} (V_{x,	ext{final}} - V_{y,	ext{final}} - L \cdot \Omega_{	ext{final}})$$
$$W_2 = rac{1}{R} (V_{x,	ext{final}} + V_{y,	ext{final}} + L \cdot \Omega_{	ext{final}})$$
$$W_3 = rac{1}{R} (V_{x,	ext{final}} + V_{y,	ext{final}} - L \cdot \Omega_{	ext{final}})$$
$$W_4 = rac{1}{R} (V_{x,	ext{final}} - V_{y,	ext{final}} + L \cdot \Omega_{	ext{final}})$$

*(Note: When $V_x = V_y$ and $\Omega = 0$, $W_1$ and $W_4$ automatically evaluate to `0`, naturally executing a $45^\circ$ diagonal move without `if/else` logic).*

---

## 6. Reference Launch File (`launch/robot_bringup.launch.py`)

```python
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('xdrive_control')
    ekf_config_path = os.path.join(pkg_share, 'config', 'ekf.yaml')

    return LaunchDescription([
        # 1. Static TF for IMU Offset (Replaces URDF) - Update x, y, z in meters
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_tf_pub',
            arguments=['--x', '0.0', '--y', '0.0', '--z', '0.05',
                       '--yaw', '0', '--pitch', '0', '--roll', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link']
        ),

        # 2. EKF Node (robot_localization)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config_path]
        ),

        # 3. Joystick Driver
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            parameters=[{'deadzone': 0.05, 'autorepeat_rate': 50.0}]
        ),

        # 4. Your 3-PID + X-Drive IK Control Node
        Node(
            package='xdrive_control',
            executable='xdrive_pid_controller',
            name='xdrive_pid_controller',
            output='screen'
        )
    ])
```

---

## 7. Step-by-Step PID Tuning Procedure (Safe Workflow)

1. **Stage 1 — Open-Loop IK Verification (Robot on Blocks):**
   * Set all `Kp = 0, Ki = 0, Kd = 0`.
   * Push left stick in all 8 directions and right stick CW/CCW. Verify all 4 wheels spin in the exact directions predicted by the IK equations (especially verify two opposite wheels stop on diagonals).
2. **Stage 2 — Tune Yaw PID First (On Floor):**
   * Drive straight forward at 50% speed with right stick untouched.
   * Increase **`Kp_yaw`** until the robot resists curving due to the unbalanced CG.
   * Add a small **`Ki_yaw`** so any remaining slow drift over 3–5 meters settles to zero.
   * Add a tiny **`Kd_yaw`** only if the robot oscillates/wobbles left-to-right.
   * Test a **$90^\circ$ button rotation** (`target_yaw += 1.5708`) to verify smooth deceleration without overshoot.
3. **Stage 3 — Tune $V_x$ and $V_y$ Velocity PIDs (On Floor):**
   * Command a pure $45^\circ$ diagonal (`Vx = 0.5, Vy = 0.5`).
   * Slowly increase **`Kp_vx`** and **`Kp_vy`** until the robot tracks a crisp $45^\circ$ line without lagging on the heavier CG side.
   * Add a small **`Ki_vx`** and **`Ki_vy`** (with strict anti-windup limits) to eliminate steady-state speed lag. Keep `Kd = 0`.

---

## 8. Crucial Things to Keep in Mind After Coding

* **Always Normalize Angles:** Whenever subtracting `target_yaw - current_yaw`, wrap the result to $[-\pi, +\pi]$ using `math.atan2(math.sin(err), math.cos(err))`. Failing to wrap causes the robot to spin $270^\circ$ the wrong way when crossing $\pm 180^\circ$.
* **Reset Integrals on Idle & State Transitions:** Always zero out `integral_x`, `integral_y`, and `integral_yaw` when releasing the sticks or switching modes; otherwise stored integral error will cause the robot to lurch when you next touch the stick.
* **No Duplicate TF Publishers:** Ensure your `hardware_bridge.py` does **not** broadcast the `odom -> base_link` TF transform—let `ekf_node` (`publish_tf: true`) be the sole broadcaster.
* **Motor Saturation Scaling:** If a combined move (`Vx + Vy + Omega`) commands any wheel above its maximum physical RPM, scale all 4 wheel speeds down proportionally (`W_i = W_i / max_W * MAX_RPM`) rather than clipping a single wheel—clipping one wheel ruins the X-drive vector direction and causes the robot to veer off-line.
* **6-DOF IMU Long-Term Yaw Reality:** Because the magnetometer is disabled, the EKF integrates `gyro_z` to track Yaw. With good boot-time bias calibration, drift will be minimal ($< 1^\circ	ext{–}2^\circ$ per minute), which is ideal for teleoperation and $90^\circ$ turns, though absolute North is arbitrary (`0.0 rad` = heading at boot).
to_do = 
* make a 4 var data matrix with a min pwm of all the wheels as an deadband , 
* ekf should have extra value of  voltage (by pwm ) as feedback ( or rpm by calculation )
* 8 direction in left joystick , 2 rotations cw, ccw in right joystick 
* use  state vector  of 6 version first and then 15 if wanted , 
* make the encoders physically at same distance along the center of robot , also the imu in center of robot , if there are any offset , declare variable of them , 
* make different physical stopping limit vars for each and every param , 







"""
PS5 DualSense Controller -> 4-Wheel Omni Robot (8 Fixed Directions)
Uses pygame for joystick input and pyserial to send commands to the robot.

Install dependencies:
    pip install pygame pyserial

Left Joystick Angle Sectors (0 deg = Forward, clockwise positive):
    -22.5 to  +22.5  -> F  (Forward)
    +22.5 to  +67.5  -> NE (Front-Right: FL & BR)
    +67.5 to +112.5  -> R  (Right crabwalk)
   +112.5 to +157.5  -> SE (Back-Right: FR & BL)
   +157.5 to -157.5  -> B  (Backward)
   -157.5 to -112.5  -> SW (Back-Left: FL & BR)
   -112.5 to  -67.5  -> L  (Left crabwalk)
    -67.5 to  -22.5  -> NW (Front-Left: FR & BL)

Joystick magnitude controls the fixed-direction speed (0..MAX_PWM).
Deadzone (stick drift filter): 0.05
"""

import math
import time
import sys
import pygame
import serial
import serial.tools.list_ports

# ============================================================
# CONFIGURATION
# ============================================================
SERIAL_PORT = None      # Set e.g. "COM3" to force a port, or leave None to auto-detect
BAUD_RATE = 115200
SEND_INTERVAL_S = 0.02  # 50 Hz update rate

DEADZONE = 0.05         # Minimum stick magnitude to ignore stick drift
MAX_PWM = 255           # Max motor PWM (0..255). Lower for safe testing (e.g., 150)

# Sector order matches ((angle_deg + 22.5) % 360) // 45
SECTORS = ["F", "NE", "R", "SE", "B", "SW", "L", "NW"]


# ============================================================
# HELPER FUNCTIONS
# ============================================================
def open_serial():
    """Open configured serial port, or auto-detect a likely USB serial device."""
    port = SERIAL_PORT
    if port is None:
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            print("[WARN] No serial ports found. Running in dry-run (print-only) mode.")
            return None
        port = ports[0].device
        print(f"[INFO] Auto-selected serial port: {port} ({ports[0].description})")

    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=0.1)
        time.sleep(2.0)  # Wait for Arduino/microcontroller reset on serial open
        print(f"[INFO] Connected to {port} at {BAUD_RATE} baud.")
        return ser
    except serial.SerialException as e:
        print(f"[WARN] Could not open {port}: {e}. Running in dry-run mode.")
        return None


port = 'COM3'

def compute_command(lx: float, ly: float) -> tuple[str, int, float]:
    """
    Convert left joystick (lx, ly) with ly=+1 forward into:
      (direction_code, pwm_speed, angle_deg)
    """
    mag = math.hypot(lx, ly)

    # Stick drift deadzone
    if mag < DEADZONE:
        return "S", 0, 0.0

    # Angle with 0 deg = Forward (+ly), +90 deg = Right (+lx), -90 deg = Left (-lx)
    angle_deg = math.degrees(math.atan2(lx, ly))

    # Snap into one of the 8 fixed 45-degree sectors
    # Front sector covers [-22.5, +22.5)
    sector_idx = int(((angle_deg + 22.5) % 360.0) // 45.0)
    direction = SECTORS[sector_idx]

    # Rescale magnitude from [DEADZONE, 1.0] -> [0, MAX_PWM]
    norm_mag = min((mag - DEADZONE) / (1.0 - DEADZONE), 1.0)
    speed = int(round(norm_mag * MAX_PWM))

    if speed == 0:
        direction = "S"

    return direction, speed, angle_deg


def send_cmd(ser, direction: str, speed: int):
    packet = f"{direction},{speed}\n"
    if ser is not None and ser.is_open:
        try:
            ser.write(packet.encode("ascii"))
        except serial.SerialException as e:
            print(f"\n[ERROR] Serial write failed: {e}")


# ============================================================
# MAIN LOOP
# ============================================================
def main():
    pygame.init()
    pygame.joystick.init()

    if pygame.joystick.get_count() == 0:
        print("[ERROR] No controller detected. Connect your PS5 controller and retry.")
        sys.exit(1)

    joy = pygame.joystick.Joystick(0)
    joy.init()
    print(f"[INFO] Controller connected: {joy.get_name()}")

    ser = open_serial()

    last_send = 0.0
    last_packet = None

    print("[INFO] Running. Move LEFT stick to drive (Ctrl+C to quit).")
    try:
        while True:
            pygame.event.pump()

            # Axis 0: Left stick X (-1 left, +1 right)
            # Axis 1: Left stick Y (-1 up/forward, +1 down/backward) -> negate for +1 forward
            lx = joy.get_axis(0)
            ly = -joy.get_axis(1)

            direction, speed, angle_deg = compute_command(lx, ly)
            packet = (direction, speed)

            now = time.monotonic()
            if packet != last_packet or (now - last_send) >= SEND_INTERVAL_S:
                send_cmd(ser, direction, speed)
                last_send = now
                last_packet = packet
                print(
                    f"\rDIR: {direction:<2} | SPEED: {speed:3d} | "
                    f"ANGLE: {angle_deg:6.1f} deg | X: {lx:+.2f} Y: {ly:+.2f}   ",
                    end="",
                    flush=True,
                )

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\n[INFO] Exiting...")
    finally:
        # Safety stop before closing
        send_cmd(ser, "S", 0)
        if ser is not None and ser.is_open:
            ser.close()
        pygame.quit()


if __name__ == "__main__":
    main()




// ============================================================
// 4-Wheel Omni Robot (X-Configuration) - 8 Fixed Directions
// Cytron Motor Drivers (DIR + PWM)
// ============================================================
//
// Wheel Layout (Top View, 45 deg omni wheels):
//
//    FL /      \ FR      (+) drives wheel toward Forward/Up
//        [    ]
//    BL \      / BR
//
// Positive DIR (HIGH) + PWM moves all 4 wheels FORWARD.
//
// Force Vectors for each wheel when set to +1:
//   FL = +1 -> NE (+x, +y)
//   FR = +1 -> NW (-x, +y)
//   BL = +1 -> NW (-x, +y)
//   BR = +1 -> NE (+x, +y)
//
// INVERSE KINEMATICS EQUATIONS (positive = wheel moves robot forward)
//   Vx = Right (+1) / Left (-1)
//   Vy = Forward (+1) / Backward (-1)
//   W  = Rotate CW (+1) / CCW (-1)
//
//   FL = Vy + Vx + W
//   FR = Vy - Vx - W
//   BL = Vy - Vx + W
//   BR = Vy + Vx - W
//
// Serial Protocol (115200 baud, line ending: Newline):
//   "<DIR>,<SPEED>\n"
//   DIR   : S, F, NE, R, SE, B, SW, L, NW
//   SPEED : 0..255
//
//   Bench test one wheel at a time (FL -> FR -> BL -> BR, 1s each):
//   "T,120\n"
// ============================================================

#include <Arduino.h>
#include <CytronMotorDriver.h>

// ============================================================
// MOTOR PIN CONFIGURATION  (order: FL, FR, BL, BR)
// ============================================================
const uint8_t MOTOR_PWM[4] = {4, 5, 6, 8};
const uint8_t MOTOR_DIR[4] = {29, 30, 32, 12};
// Cytron motor driver instances in PWM_DIR mode (PWM pin, DIR pin)
CytronMD motors[4] = {
  CytronMD(PWM_DIR, MOTOR_PWM[0], MOTOR_DIR[0]),  // FL
  CytronMD(PWM_DIR, MOTOR_PWM[1], MOTOR_DIR[1]),  // FR
  CytronMD(PWM_DIR, MOTOR_PWM[2], MOTOR_DIR[2]),  // BL
  CytronMD(PWM_DIR, MOTOR_PWM[3], MOTOR_DIR[3])   // BR
};

// If a wheel runs backward when given positive speed, flip its entry to true.
const bool MOTOR_INVERT[4] = {false, false, false, false};

// Serial & Safety
const unsigned long SERIAL_BAUD = 115200;
const unsigned long CMD_TIMEOUT_MS = 500;  // Stop motors if no packet received

// Maximum PWM output (0..255). Lower this for initial bench testing!
const uint8_t MAX_PWM = 255;

// ============================================================
// 8-DIRECTION KINEMATICS TABLE  (order: FL, FR, BL, BR)
// Values: +1 = forward, 0 = stop, -1 = reverse
// ============================================================
enum Direction : uint8_t {
  DIR_S  = 0,  // Stop
  DIR_F  = 1,  // Forward  (North)      [-22.5, +22.5]
  DIR_NE = 2,  // Front-Right (NE)      [+22.5, +67.5]
  DIR_R  = 3,  // Right    (East)       [+67.5, +112.5]
  DIR_SE = 4,  // Back-Right  (SE)      [+112.5, +157.5]
  DIR_B  = 5,  // Backward (South)      [+157.5, -157.5]
  DIR_SW = 6,  // Back-Left   (SW)      [-157.5, -112.5]
  DIR_L  = 7,  // Left     (West)       [-112.5, -67.5]
  DIR_NW = 8   // Front-Left  (NW)      [-67.5, -22.5]
};

const int8_t DIR_MATRIX[9][4] = {
  // FL, FR, BL, BR
  {  0,  0,  0,  0 },  // S  (Stop)
  {  1,  1,  1,  1 },  // F  (Forward)
  {  1,  0,  0,  1 },  // NE (Front-Right: FL & BR active)
  {  1, -1, -1,  1 },  // R  (Right crabwalk)
  {  0, -1, -1,  0 },  // SE (Back-Right: FR & BL reverse)
  { -1, -1, -1, -1 },  // B  (Backward)
  { -1,  0,  0, -1 },  // SW (Back-Left: FL & BR reverse)
  { -1,  1,  1, -1 },  // L  (Left crabwalk)
  {  0,  1,  1,  0 }   // NW (Front-Left: FR & BL active)
};

// State
char inputBuf[32];
uint8_t inputLen = 0;
unsigned long lastCmdTime = 0;

// ============================================================
// MOTOR CONTROL HELPERS
// ============================================================
void setMotor(uint8_t index, int16_t signedPwm) {
  if (MOTOR_INVERT[index]) {
    signedPwm = -signedPwm;
  }

  signedPwm = constrain(signedPwm, -MAX_PWM, MAX_PWM);
  motors[index].setSpeed(signedPwm);
}

void applyDirection(Direction dir, uint8_t speed) {
  uint8_t clampedSpeed = (speed > MAX_PWM) ? MAX_PWM : speed;
  for (uint8_t i = 0; i < 4; i++) {
    int16_t pwm = (int16_t)DIR_MATRIX[dir][i] * clampedSpeed;
    setMotor(i, pwm);
  }
}

void stopAllMotors() {
  applyDirection(DIR_S, 0);
}

// ============================================================
// SERIAL COMMAND PARSER
// ============================================================
Direction parseDirectionCode(const char* code) {
  if (strcmp(code, "F")  == 0) return DIR_F;
  if (strcmp(code, "NE") == 0) return DIR_NE;
  if (strcmp(code, "R")  == 0) return DIR_R;
  if (strcmp(code, "SE") == 0) return DIR_SE;
  if (strcmp(code, "B")  == 0) return DIR_B;
  if (strcmp(code, "SW") == 0) return DIR_SW;
  if (strcmp(code, "L")  == 0) return DIR_L;
  if (strcmp(code, "NW") == 0) return DIR_NW;
  return DIR_S;
}

void runWheelTest(uint8_t speed) {
  const char* names[4] = {"FL", "FR", "BL", "BR"};
  uint8_t testSpeed = (speed > MAX_PWM) ? MAX_PWM : speed;
  stopAllMotors();
  for (uint8_t i = 0; i < 4; i++) {
    Serial.print("Testing ");
    Serial.print(names[i]);
    Serial.print(" (PWM=");
    Serial.print(MOTOR_PWM[i]);
    Serial.print(", DIR=");
    Serial.print(MOTOR_DIR[i]);
    Serial.println(") FORWARD...");
    setMotor(i, testSpeed);
    delay(1000);
    setMotor(i, 0);
    delay(300);
  }
  Serial.println("Test complete.");
  lastCmdTime = millis();
}

void handleCommand(char* line) {
  char* comma = strchr(line, ',');
  if (!comma) return;

  *comma = '\0';
  const char* dirStr = line;
  int speedVal = atoi(comma + 1);
  speedVal = constrain(speedVal, 0, 255);

  if (strcmp(dirStr, "T") == 0) {
    runWheelTest((uint8_t)speedVal);
    return;
  }

  Direction dir = parseDirectionCode(dirStr);
  if (speedVal == 0) {
    dir = DIR_S;
  }

  applyDirection(dir, (uint8_t)speedVal);
  lastCmdTime = millis();
}

void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;

    if (c == '\n') {
      if (inputLen > 0) {
        inputBuf[inputLen] = '\0';
        handleCommand(inputBuf);
        inputLen = 0;
      }
    } else if (inputLen < sizeof(inputBuf) - 1) {
      inputBuf[inputLen++] = c;
    } else {
      // Buffer overflow protection: discard malformed line
      inputLen = 0;
    }
  }
}

// ============================================================
// SETUP & LOOP
// ============================================================
void setup() {
  Serial.begin(SERIAL_BAUD);

  stopAllMotors();
  lastCmdTime = millis();
}

void loop() {
  readSerial();

  // Safety watchdog: stop robot if communication drops
  if (millis() - lastCmdTime > CMD_TIMEOUT_MS) {
    stopAllMotors();
  }
}







