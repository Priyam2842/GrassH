# Differential Drive Odometry Node (ROS 2)

A lightweight ROS 2 node that calculates dead-reckoning odometry for a differential-drive robot using motor feedback (ERPM) from dual VESC controllers. 

This node computes the robot's linear and angular velocity based on forward kinematics, integrates the velocities over time to estimate the robot's pose ($x$, $y$, $yaw$), and publishes a standard `nav_msgs/msg/Odometry` message. It is designed to work seamlessly with sensor fusion nodes like `robot_localization` (EKF).

---

## Features
* **Kinematics:** Converts raw Electric RPM (ERPM) from left and right wheels to meters per second (m/s).
* **Hardware Adaptation:** Handles inverted/mirrored motor mountings (automatically negates the right VESC's raw speed feedback).
* **Velocity Clamping:** Safety limits on maximum allowable velocity inputs to prevent spikes from wheel slip.
* **EKF-Ready Covariance:** Populates custom pose and twist covariance matrices, factoring in higher velocity uncertainty due to potential wheel slip.
* **TF-Friendly:** Publishes only the `/odom` message topic without broadcasting a conflicting TF transform, allowing an EKF node to manage the `odom -> base_link` transform.

---

## Requirements & Dependencies

* **ROS 2** (Humble, Iron, or Jazzy)
* **Python Dependencies:** `rclpy`, `tf_transformations` (requires `transforms3d`)
* **Message Packages:** `vesc_msgs`, `nav_msgs`, `geometry_msgs`

---

## Subscribed Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/sensors/core_left_front` | `vesc_msgs/msg/VescStateStamped` | State telemetry from the left-side VESC (expects `state.speed` in ERPM). |
| `/sensors/core_right_front` | `vesc_msgs/msg/VescStateStamped` | State telemetry from the right-side VESC (expects `state.speed` in ERPM). |

## Published Topics

| Topic | Type | Description |
| :--- | :--- | :--- |
| `/odom` | `nav_msgs/msg/Odometry` | Computed 2D pose estimate and 2D twist (velocity) components. |

---

## Parameters

You can configure these parameters via a ROS 2 launch file or parameters YAML file.

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `wheel_base` | `float` | `0.39` | The track width (distance between left and right wheels) in meters. |
| `erpm_per_mps_left` | `float` | `8000.0` | Conversion factor (ERPM per m/s) for the left wheel. |
| `erpm_per_mps_right` | `float` | `8000.0` | Conversion factor (ERPM per m/s) for the right wheel. |
| `max_speed_mps` | `float` | `3.0` | Absolute ceiling for speed capping (m/s). |

---

## Mathematical Model

The node uses the standard kinematic model for differential drive robots run at a **50 Hz** update loop ($dt = 0.02s$):

1. **Linear Velocity ($v$):**
   $$v = \frac{v_{left} + v_{right}}{2}$$

2. **Angular Velocity ($\omega$):**
   $$\omega = \frac{v_{right} - v_{left}}{\text{wheel\_base}}$$

3. **Pose Integration:**
   $$x_{t} = x_{t-1} + v \cdot \cos(\theta) \cdot dt$$
   $$y_{t} = y_{t-1} + v \cdot \sin(\theta) \cdot dt$$
   $$\theta_{t} = \theta_{t-1} + \omega \cdot dt$$

---

## How to Run

1. Ensure the script is executable:
   ```bash
   chmod +x diff_odom_node.py
