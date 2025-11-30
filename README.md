# OpenManipulator-X ROS 2 Control (Dockerized)

A ROS 2 Humble workspace for the OpenManipulator-X robot arm, featuring custom Impedance Control and Gravity Compensation algorithms implemented in pure Python using KDL.

## 🚀 Features

* **Dockerized Environment:** Zero-setup development environment using VS Code Dev Containers. Works on Windows (WSL 2), Linux, and Mac.
* **Custom Impedance Tracker:** * Implements Cartesian path tracking (Straight Line trajectory).
    * Solves Inverse Kinematics (IK) locally using `PyKDL` (Levenberg-Marquardt solver).
    * Bypasses external MoveIt services for real-time control.
* **Gravity Compensation:**
    * Calculates dynamic joint torques $G(q)$ required to hold the arm against gravity.
    * Parses URDF/Xacro models manually using `urdf_parser_py` to build kinematic chains without C++ dependencies.
* **No-Dependency Architecture:** Solves the common `kdl_parser` build issues by implementing a custom URDF-to-KDL parser in Python.

## 🛠️ Prerequisites

* [Docker Desktop](https://www.docker.com/products/docker-desktop/)
* [VS Code](https://code.visualstudio.com/)
* [Remote Development Extension Pack](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.vscode-remote-extensionpack)

## 📦 Installation

1.  Clone this repository:
    ```bash
    git clone [https://github.com/IntrovertInDisguise/RobotisOM-X-Cartesian-impedance-tracking-ROS2.git](https://github.com/IntrovertInDisguise/RobotisOM-X-Cartesian-impedance-tracking-ROS2.git)
    ```
2.  Open the folder in **VS Code**.
3.  When prompted, click **"Reopen in Container"**.
    * *This will automatically build the ROS 2 Humble environment, install dependencies, and compile the workspace.*

## ▶️ Usage

### 1. Launch the Simulation
Open a terminal in VS Code and run:
```bash
ros2 launch open_manipulator_x_bringup gazebo.launch.py