#  Autonomous Mobile Manipulation Robot (AMMR)
### Design and Implementation of a Mobile Robot System with Arm Manipulator for Automated Box Transport

[![Python](https://img.shields.io/badge/Python-3.8-blue.svg)](https://www.python.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.6-green.svg)](https://opencv.org/)
[![YOLOv5](https://img.shields.io/badge/YOLO-v5-yellow.svg)](https://github.com/ultralytics/yolov5)
[![Platform](https://img.shields.io/badge/Platform-STM32-orange.svg)](https://www.st.com/)

> **⚠️ Disclaimer:** This repository contains the source code for a graduation thesis project developed on custom hardware. The code is intended for **reference and research purposes** (algorithmic logic, system architecture, computer vision pipelines) and is not designed to be "plug-and-play" on generic systems.

## A. Demo

**[Click here to watch the full demonstration video on YouTube](https://www.youtube.com/watch?v=hqBwiXFKsbs)**


<p align="center">
  <img src="images\workspace.jpg" alt="Wiring Diagram" width="500"/>
  <br>
  <em>Figure 1: System Robot and Workspace.</em>
</p>

## B. Overview

In the context of Industry 4.0 and logistics automation, this project presents a complete **Autonomous Mobile Manipulation Robot (AMMR)** capable of performing complex "piece-picking" tasks. The robot can autonomously navigate a warehouse environment, locate specific storage units, manipulate drawers, identify target boxes using AI, and transport them to a designated location.

### Key Capabilities:
1.  **Omnidirectional Mobility:** Based on a Mecanum-wheeled chassis.
2.  **3D Perception:** Custom Stereo Vision system for depth estimation and object pose estimation.
3.  **AI Recognition:** YOLOv5 integration for robust object detection.
4.  **Precision Manipulation:** 4-DOF Robotic Arm with custom Inverse Kinematics.

<p align="center">
  <img src="images\system_overview.jpg" alt="Wiring Diagram" width="500"/>
  <br>
  <em>Figure 2: Overview System.</em>
</p>

## C. System Architecture

The software is designed using a **Master-Slave**  a hybrid hierarchical control architecture communicating via **TCP/IP**:

### 1. Master Station (PC)
*   **Role:** Central Command, Global Monitoring & Localization mobile robot.
*   **Functions:** 
    *   Global localization using an overhead fixed camera (ArUco markers).
    *   Global path planning (A* Algorithm).
    *   Graphical User Interface (GUI) built with PyQt5.

### 2. Robot Slave (Onboard Laptop + STM32)
*   **Role:** Real-time Processing & Actuation.
*   **Functions:**
    *   **Vision Processing:** Stereo image capture, Disparity mapping, Point Cloud generation, YOLOv5 inference.
    *   **Local Control:** Receiving high-level commands, executing Inverse Kinematics, trajectory planning (LSPB).
    *   **Sensor Fusion:** EKF (Extended Kalman Filter) fusing Odometry and IMU data.

<p align="center">
  <img src="images\architecture_diagram.jpg" alt="Wiring Diagram" width="500"/>
  <br>
  <em>Figure 3: Architecture Diagram.</em>
</p>

## D. Key Algorithms & Technologies

This repository serves as a reference implementation for the following advanced topics:

### 1. Navigation & Localization
*   **Sensor Fusion:** Implementation of **Extended Kalman Filter (EKF)** to estimate robot pose $(x, y, \theta)$ by fusing Encoder data, IMU (GY-87) and External Tracking Camera System.
*   **Path Planning:** **A* (A-Star)** algorithm on a hierarchical costmap, optimized with **String Pulling** for smooth trajectories.
*   **Control:** **Sliding Mode Control (SMC)** combined with PID for robust trajectory tracking on the Mecanum base.

### 2. Computer Vision (3D)
*   **Object Detection:** Custom trained **YOLOv5s** model for box detection.
*   **Stereo Vision Pipeline:** 
    *   Camera Calibration & Rectification.
    *   Disparity Map calculation using **StereoSGBM** (Semi-Global Block Matching).
    *   Post-filtering with **WLS (Weighted Least Squares)** filter for noise reduction.
*   **Pose Estimation:** 3D Point Cloud reconstruction and Plane Fitting using **RANSAC** to determine the exact pick-and-place coordinates.

### 3. Robotic Arm Control
*   **Kinematics:** Analytical solution for Forward and Inverse Kinematics of a 4-DOF arm.
*   **Trajectory Planning:** **LSPB** (Linear Segments with Parabolic Blends) in joint space for smooth motion profiles.

## E. Project Structure

```bash
├── Master_station/      # Python code for the Master PC (GUI, Path Planning, Server)
├── Robot_slave/         # Python code for the Onboard PC (Vision, AI, Client)
├── firmware/            # C/C++ Firmware for STM32F103 (Motor control, PID, Sensors)
├── docs/                # Thesis report and documentation
└── images/              # Images for this README
```
##  Hardware Specifications
The code is tailored for the following hardware setup:

| Component | Specification |
| :--- | :--- |
| **Microcontroller** | STM32F103C8T6 (ARM Cortex-M3)|
| **Mobile Base** | 4x Mecanum Wheels with JGB37-520 DC Motors (w/ Encoders) |
| **IMU** | GY-87 (MPU6050 + HMC5883L) |
| **Vision Sensor** | Custom Stereo Camera Setup |
| **Actuators (Arm)** | Stepper Motors (Base) + DC Motors (Joints) + Servos (Gripper) |
| **Compute** | Laptop (Master) + Laptop (Onboard Slave) |

## 👨‍💻 Authors

*   **Van Ba Thuc**
*   **Nguyen Nguyen Khoi**

**Supervisor:** Assoc. Prof. Dr. Nguyen Tan Luy  
*Ho Chi Minh City University of Technology (HCMUT)*