FROM osrf/ros:humble-desktop

# Set environment variables to non-interactive (prevents prompts)
ENV DEBIAN_FRONTEND=noninteractive

# 1. Install System Dependencies
# We add python3-pip and the URDF/Xacro tools we needed
# ... inside your Dockerfile ...
RUN apt-get update && apt-get install -y \
    python3-pip \
    ros-humble-xacro \
    ros-humble-joint-state-publisher-gui \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-gazebo-ros2-control \
    ros-humble-moveit \
    && rm -rf /var/lib/apt/lists/*

# 2. Install Python Dependencies
# This installs the parser required for our No-Dependency Gravity Node
RUN pip3 install urdf_parser_py

# 3. Setup the Workspace (Optional but good practice)
# This adds the sourcing command to .bashrc automatically
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc