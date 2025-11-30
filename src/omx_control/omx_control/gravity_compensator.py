# 

#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import subprocess

import PyKDL
from urdf_parser_py.urdf import URDF 
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

class GravityCompensator(Node):
    def __init__(self):
        super().__init__('gravity_compensator')

        # --- 1. DECLARE PARAMETERS ---
        self.declare_parameter('kinetic_friction', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('effort_offsets', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('torque_scaling', [1.0, 1.0, 1.0, 1.0])

        # --- 2. LOAD PARAMETERS ---
        self.kinetic_friction = self.get_parameter('kinetic_friction').value
        self.effort_offsets = self.get_parameter('effort_offsets').value
        self.torque_scaling = self.get_parameter('torque_scaling').value
        
        self.get_logger().info(f"Loaded Friction Config: {self.kinetic_friction}")

        # --- 3. LOAD MODEL (Robust Xacro) ---
        urdf_path = '/workspaces/ros2_ws/install/open_manipulator_x_description/share/open_manipulator_x_description/urdf/open_manipulator_x.urdf.xacro'
        
        try:
            cmd = ['xacro', urdf_path]
            xml_string = subprocess.check_output(cmd).decode('utf-8')
            
            if '<robot>' in xml_string or '<robot >' in xml_string:
                xml_string = xml_string.replace('<robot>', '<robot name="open_manipulator_x">')
                xml_string = xml_string.replace('<robot >', '<robot name="open_manipulator_x">')

            self.setup_kdl_manual(xml_string)
            self.get_logger().info("Gravity Model Loaded Successfully!")
            
        except Exception as e:
            self.get_logger().error(f"Model Load Failed: {e}")
            return

        # --- 4. COMMUNICATION ---
        self.current_joints = None
        self.current_velocities = None
        self.num_joints = 4

        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.torque_pub = self.create_publisher(Float64MultiArray, '/gravity_compensation_torques', 10)
        self.create_timer(0.01, self.control_loop)

    def setup_kdl_manual(self, urdf_string):
        """Manually build KDL Chain"""
        robot = URDF.from_xml_string(urdf_string)
        self.chain = PyKDL.Chain()
        link_map = {link.name: link for link in robot.links}
        joint_map = {joint.name: joint for joint in robot.joints}
        
        chain_sequence = [
            ('link1', 'joint1', 'link2'),
            ('link2', 'joint2', 'link3'),
            ('link3', 'joint3', 'link4'),
            ('link4', 'joint4', 'link5'), 
        ]

        for (parent, joint, child) in chain_sequence:
            if joint not in joint_map or child not in link_map: continue
            j_data, l_data = joint_map[joint], link_map[child]
            
            kdl_joint = PyKDL.Joint(PyKDL.Joint.RotZ)
            
            rpy = j_data.origin.rpy
            rot = PyKDL.Rotation.RPY(rpy[0], rpy[1], rpy[2])
            frame = PyKDL.Frame(rot, PyKDL.Vector(*j_data.origin.xyz))
            
            mass = l_data.inertial.mass
            inertia = PyKDL.RotationalInertia(
                l_data.inertial.inertia.ixx, l_data.inertial.inertia.iyy, l_data.inertial.inertia.izz
            )
            
            segment = PyKDL.Segment(child, kdl_joint, frame, 
                                    PyKDL.RigidBodyInertia(mass, PyKDL.Vector(*l_data.inertial.origin.xyz), inertia))
            self.chain.addSegment(segment)

        self.dyn_solver = PyKDL.ChainDynParam(self.chain, PyKDL.Vector(0, 0, -9.81))

    def joint_state_callback(self, msg):
        if len(msg.position) < 4: return
        self.current_joints = PyKDL.JntArray(self.num_joints)
        for i in range(4):
            self.current_joints[i] = msg.position[i]
        
        self.current_velocities = [0.0] * 4
        if len(msg.velocity) >= 4:
            self.current_velocities = list(msg.velocity[:4])

    def control_loop(self):
        if not hasattr(self, 'dyn_solver') or self.current_joints is None: return

        G_torques = PyKDL.JntArray(self.num_joints)
        self.dyn_solver.JntToGravity(self.current_joints, G_torques)

        final_torques = []
        for i in range(self.num_joints):
            gravity = G_torques[i]
            friction = self.kinetic_friction[i] * self.current_velocities[i]
            total = (gravity * self.torque_scaling[i]) + friction + self.effort_offsets[i]
            final_torques.append(total)

        msg = Float64MultiArray()
        msg.data = final_torques
        self.torque_pub.publish(msg)
        self.get_logger().info(f"Torques: {[round(t, 3) for t in msg.data]}", throttle_duration_sec=1.0)

def main(args=None):
    rclpy.init(args=args)
    node = GravityCompensator()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()