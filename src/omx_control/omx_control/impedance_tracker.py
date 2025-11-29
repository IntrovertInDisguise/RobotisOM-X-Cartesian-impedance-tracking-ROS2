#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import time
import xacro # Import the xacro library

import PyKDL
from kdl_parser_py.urdf import treeFromUrdfModel
from urdf_parser_py.urdf import URDF
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class ImpedanceTrackerKDL(Node):
    def __init__(self):
        super().__init__('impedance_tracker')

        # --- 1. PROCESS XACRO TO URDF ---
        # Path to the xacro file
        xacro_path = '/workspaces/ros2_ws/install/open_manipulator_x_description/share/open_manipulator_x_description/urdf/open_manipulator_x.urdf.xacro'
        
        try:
            # compile the xacro file into a pure URDF string
            doc = xacro.process_file(xacro_path)
            robot_desc = doc.toxml()
            self.setup_kdl(robot_desc)
            self.get_logger().info("Xacro processed and KDL Chain built!")
        except Exception as e:
            self.get_logger().error(f"Could not process Xacro: {e}")
            # Fallback path just in case
            self.get_logger().error(f"Checked path: {xacro_path}")
            return

        # --- 2. CONFIGURATION ---
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current_joints = None 
        
        # Circle Parameters
        self.center_y = 0.0
        self.center_z = 0.25
        self.radius = 0.05
        self.speed = 1.0

        # --- 3. COMMUNICATION SETUP ---
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

        self.start_time = time.time()
        self.timer = self.create_timer(0.05, self.control_loop) # 20Hz

    def setup_kdl(self, urdf_string):
        """Builds the Kinematic Chain from the URDF string"""
        robot = URDF.from_xml_string(urdf_string)
        success, tree = treeFromUrdfModel(robot)
        
        if not success:
            raise Exception("Failed to extract KDL tree from URDF")

        # Chain from Base Link to End Effector
        # Note: 'link1' is usually the base for OpenManipulator
        base_link = 'link1'
        end_link = 'end_effector_link'
        self.kdl_chain = tree.getChain(base_link, end_link)
        
        # Create IK Solver (Levenberg-Marquardt)
        self.ik_solver = PyKDL.ChainIkSolverPos_LMA(self.kdl_chain)

    def joint_state_callback(self, msg):
        """Syncs the KDL internal state with real robot joints"""
        # Ensure we have enough joints before trying to map them
        if len(msg.position) < 4: return
        
        self.current_joints = PyKDL.JntArray(4)
        
        # WARNING: This assumes joints arrive in order [1, 2, 3, 4]
        # A robust solution maps names, but for now this works in simulation
        for i in range(4):
            self.current_joints[i] = msg.position[i]

    def control_loop(self):
        if not hasattr(self, 'kdl_chain') or self.current_joints is None:
            return

        t = time.time() - self.start_time
        
        # --- 4. CALCULATE TARGET (Circle) ---
        target_frame = PyKDL.Frame()
        target_frame.M = PyKDL.Rotation.Identity() 
        
        # Circle Trajectory
        x = 0.28 
        y = self.center_y + self.radius * math.cos(self.speed * t)
        z = self.center_z + self.radius * math.sin(self.speed * t)
        target_frame.p = PyKDL.Vector(x, y, z)

        # --- 5. SOLVE IK ---
        q_out = PyKDL.JntArray(4)
        result = self.ik_solver.CartToJnt(self.current_joints, target_frame, q_out)

        if result >= 0: 
            self.publish_command(q_out)
        else:
            self.get_logger().warn("IK Failed - Point out of reach?")

    def publish_command(self, q_kdl):
        msg = JointTrajectory()
        msg.joint_names = self.joint_names
        
        point = JointTrajectoryPoint()
        point.positions = [q_kdl[0], q_kdl[1], q_kdl[2], q_kdl[3]]
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 50000000 # 50ms
        
        msg.points.append(point)
        self.traj_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ImpedanceTrackerKDL()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()