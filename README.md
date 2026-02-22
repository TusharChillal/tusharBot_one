# 🤖 TusharBot One – ROS2 Modular Rover Platform

![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)
![ROS2](https://img.shields.io/badge/ROS2-Jazzy-green)

**TusharBot One** is a modular, ROS2-powered differential drive rover platform designed for rapid experimentation in robotics, teleoperation, and perception-based control. It is built with a scalable architecture, efficient power distribution, and clear separation of hardware/software components — making it ideal for extending into SLAM, GPS navigation, or autonomous exploration.

![tusharBor_one](https://github.com/user-attachments/assets/52df32cd-5366-4c4f-b9cf-36f8c8bef622)

---

## 📋 Table of Contents
- [Key Highlights](#-key-highlights)
- [Hardware Components](#-hardware-components)
- [System Architecture](#-system-architecture)
- [Installation](#-installation)
- [Usage](#-usage)
- [Configuration](#-configuration)
- [Troubleshooting](#-troubleshooting)
- [Contributing](#-contributing)
- [License](#-license)

---

## 🚀 Key Highlights

- 🔧 **Modular ROS2 Architecture** – Independent nodes for control, serial communication, and vision.
- 🔌 **Custom Power System** – Li-ion battery + BMS + buck converters for clean, reliable power.
- 🎮 **Joystick & Keyboard Teleoperation** – Integrates `teleop_twist_joy` and `teleop_twist_keyboard`.
- 📷 **Vision-Based Tracking** – Face and hand tracking nodes included for interactive robotics.
- ⚙️ **Microcontroller Flexibility** – ESP32 handles motor control via serial PWM bridge.
- 🧠 **Sensor-Ready Design** – Future expansion: GPS, IMU, Lidar, SLAM, servo pan/tilt camera.

---

## 🛠️ Hardware Components

| Component              | Description                                     |
|------------------------|-------------------------------------------------|
| **Main SBC**           | Raspberry Pi 5 (with ROS 2 Jazzy)               |
| **Motor Controller**   | L298N H-Bridge (MOSFET driver recommended)      |
| **Microcontroller**    | ESP32 (handles motor PWM via serial bridge)     |
| **Motors**             | 4x DC Geared Motors                             |
| **Power Supply**       | 3x 18650 Li-ion Cells (3S) + BMS                |
| **Buck Converters**    | XL4015 for Pi, Mini560 for fans/servos          |
| **Cooling**            | 40mm 5V DC Fan                                  |
| **Controller**         | USB or Bluetooth Gamepad / Joystick             |
| **Future Add-ons**     | Camera, Lidar, GPS, IMU, 2x Servo Motors        |

---

## 🧭 System Architecture

### Joystick Mode
```mermaid
graph TD;
    Joystick[Joystick/Gamepad] -->|USB/BT| JoyNode[joy_node];
    JoyNode -->|/joy| TeleopNode[teleop_twist_joy];
    TeleopNode -->|/cmd_vel| JoystickController[joystick_controller.py];
    JoystickController -->|/motor_commands| ESP32Bridge[esp32_serial_bridge.py];
    ESP32Bridge -->|Serial| ESP32[ESP32 Microcontroller];
    ESP32 -->|PWM| MotorDriver[L298N Motor Driver];
    MotorDriver --> Motors[DC Motors];
```

### Vision Tracking Mode
```mermaid
graph TD;
    Camera[USB Camera] -->|rpicam-vid| Streamer[camera_streamer.py];
    Streamer -->|/camera/image_raw| Tracker[face_tracker.py / hand_rover_controller.py];
    Tracker -->|/motor_commands| ESP32Bridge[esp32_serial_bridge.py];
    Tracker -->|/servo_commands| ESP32Bridge;
```

---

## 📥 Installation

### Prerequisites
- **ROS 2 Jazzy** installed on Raspberry Pi 5.
- **Python 3** with dependencies (`pyserial`, `opencv-python`, `mediapipe`).
- **ESP32** flashed with provided firmware.

### Building the Package
1.  **Clone the repository** into your ROS 2 workspace `src` folder:
    ```bash
    cd ~/ros2_ws/src
    git clone https://github.com/yourusername/tusharBot_one.git
    ```

2.  **Install dependencies**:
    ```bash
    cd ~/ros2_ws
    rosdep install --from-paths src --ignore-src -r -y
    ```

3.  **Build the workspace**:
    ```bash
    colcon build --packages-select tusharBot_one
    ```

4.  **Source the setup file**:
    ```bash
    source install/setup.bash
    ```

---

## 🕹️ Usage

### 1. Basic Control (Joystick)
Launch the robot control system with joystick support:
```bash
ros2 launch tusharBot_one robot_control.launch.py
```

### 2. Vision Tracking
Launch the face tracking system:
```bash
ros2 launch tusharBot_one tracking.launch.py
```

### 3. Hand Gesture Control
Run the hand gesture controller node:
```bash
ros2 run tusharBot_one hand_rover_controller
```

---

## ⚙️ Configuration

### Serial Port
The `esp32_serial_bridge` node uses `/dev/ttyACM0` by default. You can change this via launch argument:
```bash
ros2 launch tusharBot_one robot_control.launch.py serial_port:=/dev/ttyUSB0
```

### Camera Settings
Camera resolution and framerate can be adjusted in `camera_streamer.py` or via parameters (if implemented).

---

## ❓ Troubleshooting

- **Serial Permission Denied**:
  Ensure your user is in the `dialout` group:
  ```bash
  sudo usermod -aG dialout $USER
  ```
  Log out and back in for changes to take effect.

- **Camera Not Working**:
  Check if `rpicam-vid` is available and the camera is connected properly.

- **Motors Not Moving**:
  - Check battery voltage.
  - Verify ESP32 is powered and LED is on.
  - Check connections between ESP32 and Motor Driver.

---

## 🤝 Contributing

Contributions are welcome! Please see [CONTRIBUTING.md](CONTRIBUTING.md) for details on how to contribute to this project.

---

## 📄 License

This project is licensed under the Apache 2.0 License - see the [LICENSE](LICENSE) file for details.
