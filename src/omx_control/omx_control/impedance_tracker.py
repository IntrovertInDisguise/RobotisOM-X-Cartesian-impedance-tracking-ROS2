#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
import time
import subprocess

import PyKDL
from urdf_parser_py.urdf import URDF
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

class ImpedanceTrackerKDL(Node):
    def __init__(self):
        super().__init__('impedance_tracker')

        # --- 1. DECLARE & LOAD PARAMETERS ---
        self.declare_parameter('center_y', 0.0)
        self.declare_parameter('center_z', 0.25)
        self.declare_parameter('radius', 0.05)
        self.declare_parameter('speed', 1.0)

        self.center_y = self.get_parameter('center_y').value
        self.center_z = self.get_parameter('center_z').value
        self.radius = self.get_parameter('radius').value
        self.speed = self.get_parameter('speed').value

        self.get_logger().info(f"Tracking Circle: r={self.radius}, speed={self.speed}")

        # --- 2. LOAD URDF ---
        urdf_path = '/workspaces/ros2_ws/install/open_manipulator_x_description/share/open_manipulator_x_description/urdf/open_manipulator_x.urdf.xacro'
        try:
            cmd = ['xacro', urdf_path]
            xml_string = subprocess.check_output(cmd).decode('utf-8')
            if '<robot>' in xml_string or '<robot >' in xml_string:
                xml_string = xml_string.replace('<robot>', '<robot name="open_manipulator_x">')
                xml_string = xml_string.replace('<robot >', '<robot name="open_manipulator_x">')
            self.setup_kdl(xml_string)
        except Exception as e:
            self.get_logger().error(f"URDF Load Failed: {e}")
            return

        # --- 3. SETUP ---
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current_joints = None 
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.start_time = time.time()
        self.timer = self.create_timer(0.05, self.control_loop)

    def setup_kdl(self, urdf_string):
        robot = URDF.from_xml_string(urdf_string)
        
        # Build Chain Manually (Simplified for OM-X)
        self.kdl_chain = PyKDL.Chain()
        chain_def = [('joint1', 'link2'), ('joint2', 'link3'), ('joint3', 'link4'), ('joint4', 'link5')]
        
        link_map = {l.name: l for l in robot.links}
        joint_map = {j.name: j for j in robot.joints}

        for j_name, l_name in chain_def:
            j_data = joint_map[j_name]
            l_data = link_map[l_name]
            
            kdl_j = PyKDL.Joint(PyKDL.Joint.RotZ)
            fr = PyKDL.Frame(PyKDL.Rotation.RPY(*j_data.origin.rpy), PyKDL.Vector(*j_data.origin.xyz))
            seg = PyKDL.Segment(l_name, kdl_j, fr)
            self.kdl_chain.addSegment(seg)
        
        self.ik_solver = PyKDL.ChainIkSolverPos_LMA(self.kdl_chain)

    def joint_state_callback(self, msg):
        if len(msg.position) < 4: return
        self.current_joints = PyKDL.JntArray(4)
        for i in range(4): self.current_joints[i] = msg.position[i]

    def control_loop(self):
        if not hasattr(self, 'kdl_chain') or self.current_joints is None: return

        t = time.time() - self.start_time
        target_frame = PyKDL.Frame()
        target_frame.M = PyKDL.Rotation.Identity() 
        
        x = 0.28 
        y = self.center_y + self.radius * math.cos(self.speed * t)
        z = self.center_z + self.radius * math.sin(self.speed * t)
        target_frame.p = PyKDL.Vector(x, y, z)

        q_out = PyKDL.JntArray(4)
        result = self.ik_solver.CartToJnt(self.current_joints, target_frame, q_out)

        if result >= 0: 
            msg = JointTrajectory()
            msg.joint_names = self.joint_names
            point = JointTrajectoryPoint()
            point.positions = [q_out[i] for i in range(4)]
            point.time_from_start.nanosec = 50000000
            msg.points.append(point)
            self.traj_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ImpedanceTrackerKDL()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()