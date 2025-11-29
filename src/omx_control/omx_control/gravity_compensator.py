#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import subprocess

# KDL & URDF Imports
import PyKDL
from urdf_parser_py.urdf import URDF 
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

class GravityCompensator(Node):
    def __init__(self):
        super().__init__('gravity_compensator')

        # --- 1. LOAD MODEL (Direct URDF) ---
        # POINT THIS TO YOUR .urdf FILE
        urdf_path = '/workspaces/ros2_ws/install/open_manipulator_x_description/share/open_manipulator_x_description/urdf/open_manipulator_x.urdf'
        
        try:
            # DIRECT READ: We just read the text file directly.
            with open(urdf_path, 'r') as file:
                xml_string = file.read()
            
            # --- HOT FIX: Ensure Robot Name Exists ---
            # (Keep this safety check even for URDFs, just in case)
            if '<robot>' in xml_string or '<robot >' in xml_string:
                self.get_logger().warn("XML missing robot name! Injecting default name...")
                xml_string = xml_string.replace('<robot>', '<robot name="open_manipulator_x">')
                xml_string = xml_string.replace('<robot >', '<robot name="open_manipulator_x">')

            # Parse the string
            self.setup_kdl_manual(xml_string)
            self.get_logger().info("Gravity Model Loaded Successfully!")
            
        except FileNotFoundError:
            self.get_logger().error(f"URDF file not found at: {urdf_path}")
            return
        except Exception as e:
            self.get_logger().error(f"Model Load Failed: {e}")
            return

        # --- 2. SETUP COMMUNICATION (Same as before) ---
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.current_joints = None
        self.num_joints = 4

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.torque_pub = self.create_publisher(Float64MultiArray, '/gravity_compensation_torques', 10)
        self.create_timer(0.01, self.control_loop)
    # def __init__(self):
    #     super().__init__('gravity_compensator')

    #     # --- 1. LOAD MODEL (With Hot-Fix) ---
    #     xacro_path = '/workspaces/ros2_ws/install/open_manipulator_x_description/share/open_manipulator_x_description/urdf/open_manipulator_x.urdf.xacro'
        
    #     try:
    #         # Run Xacro command
    #         cmd = ['xacro', xacro_path]
    #         xml_string = subprocess.check_output(cmd).decode('utf-8')
            
    #         # --- HOT FIX: Ensure Robot Name Exists ---
    #         # If the XML starts with <robot> without a name, we inject one.
    #         if '<robot>' in xml_string or '<robot >' in xml_string:
    #             self.get_logger().warn("XML missing robot name! Injecting default name...")
    #             xml_string = xml_string.replace('<robot>', '<robot name="open_manipulator_x">')
    #             xml_string = xml_string.replace('<robot >', '<robot name="open_manipulator_x">')
            
    #         # --- DEBUG: Print first line to verify ---
    #         first_tag_index = xml_string.find('<robot')
    #         if first_tag_index != -1:
    #             end_tag_index = xml_string.find('>', first_tag_index)
    #             self.get_logger().info(f"XML Root Tag: {xml_string[first_tag_index:end_tag_index+1]}")

    #         # Parse the fixed string
    #         self.setup_kdl_manual(xml_string)
    #         self.get_logger().info("Gravity Model Loaded Successfully!")
            
    #     except subprocess.CalledProcessError as e:
    #         self.get_logger().error(f"Xacro command failed: {e}")
    #         return
    #     except Exception as e:
    #         self.get_logger().error(f"Model Load Failed: {e}")
    #         return

    #     # --- 2. SETUP COMMUNICATION ---
    #     self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
    #     self.current_joints = None
    #     self.num_joints = 4

    #     self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
    #     self.torque_pub = self.create_publisher(Float64MultiArray, '/gravity_compensation_torques', 10)
    #     self.create_timer(0.01, self.control_loop)

    def setup_kdl_manual(self, urdf_string):
        """Manually build the KDL Chain using urdf_parser_py"""
        robot = URDF.from_xml_string(urdf_string)
        
        self.chain = PyKDL.Chain()
        link_map = {link.name: link for link in robot.links}
        joint_map = {joint.name: joint for joint in robot.joints}
        
        # Hardcoded Chain for OM-X
        chain_sequence = [
            ('link1', 'joint1', 'link2'),
            ('link2', 'joint2', 'link3'),
            ('link3', 'joint3', 'link4'),
            ('link4', 'joint4', 'link5'), 
        ]

        for (parent_name, joint_name, child_name) in chain_sequence:
            if joint_name not in joint_map or child_name not in link_map:
                continue

            joint_data = joint_map[joint_name]
            child_link_data = link_map[child_name]
            
            kdl_joint = PyKDL.Joint(PyKDL.Joint.RotZ)
            
            xyz = joint_data.origin.xyz
            rpy = joint_data.origin.rpy
            rot = PyKDL.Rotation.RPY(rpy[0], rpy[1], rpy[2])
            vec = PyKDL.Vector(xyz[0], xyz[1], xyz[2])
            frame = PyKDL.Frame(rot, vec)
            
            mass = child_link_data.inertial.mass
            ixyz = child_link_data.inertial.origin.xyz
            cog = PyKDL.Vector(ixyz[0], ixyz[1], ixyz[2])
            
            ixx = child_link_data.inertial.inertia.ixx
            iyy = child_link_data.inertial.inertia.iyy
            izz = child_link_data.inertial.inertia.izz
            inertia = PyKDL.RotationalInertia(ixx, iyy, izz)
            
            segment = PyKDL.Segment(child_name, kdl_joint, frame, 
                                    PyKDL.RigidBodyInertia(mass, cog, inertia))
            self.chain.addSegment(segment)

        gravity_vector = PyKDL.Vector(0, 0, -9.81)
        self.dyn_solver = PyKDL.ChainDynParam(self.chain, gravity_vector)

    def joint_state_callback(self, msg):
        if len(msg.position) < 4: return
        self.current_joints = PyKDL.JntArray(self.num_joints)
        for i in range(4):
            self.current_joints[i] = msg.position[i]

    def control_loop(self):
        if not hasattr(self, 'dyn_solver') or self.current_joints is None:
            return

        G_torques = PyKDL.JntArray(self.num_joints)
        self.dyn_solver.JntToGravity(self.current_joints, G_torques)

        msg = Float64MultiArray()
        msg.data = [G_torques[i] for i in range(self.num_joints)]
        self.torque_pub.publish(msg)
        
        # Log to terminal
        self.get_logger().info(f"Torques: {[round(t, 3) for t in msg.data]}", throttle_duration_sec=1.0)

def main(args=None):
    rclpy.init(args=args)
    node = GravityCompensator()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()