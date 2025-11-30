#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import time
import math
import numpy as np 

# KDL & URDF
import PyKDL
from urdf_parser_py.urdf import URDF 
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from visualization_msgs.msg import Marker, MarkerArray

class AnisotropicImpedanceTracker(Node):
    def __init__(self):
        super().__init__('anisotropic_impedance_tracker')

        # --- 1. DECLARE PARAMETERS ---
        self.declare_parameters(
            namespace='',
            parameters=[
                ('start_pos', [0.33394719,0.16097567,0.15497608]), 
                ('end_pos', [0.15514577,0.07157289,0.15491552]),
                ('duration', 25.0),
                ('stiffness.x', 800.0), ('stiffness.y', 200.0), ('stiffness.z', 1000.0), ('stiffness.rot', 20.0),
                ('damping.x', 50.0), ('damping.y', 20.0), ('damping.z', 80.0), ('damping.rot', 1.0),
                ('friction', [0.0]*4), 
                ('torque_scaling', [1.0]*4)
            ]
        )

        # --- 2. LOAD CONFIGURATION ---
        # Trajectory Geometry
        self.p_start = np.array(self.get_parameter('start_pos').value)
        self.p_end = np.array(self.get_parameter('end_pos').value)
        self.duration = self.get_parameter('duration').value
        
        # Control Gains (Decided by YAML)
        k_vals = [self.get_parameter(f'stiffness.{ax}').value for ax in ['x','y','z']] + [self.get_parameter('stiffness.rot').value]*3
        d_vals = [self.get_parameter(f'damping.{ax}').value for ax in ['x','y','z']] + [self.get_parameter('damping.rot').value]*3
        
        self.K = np.array(k_vals)
        self.D = np.array(d_vals)
        self.friction = np.array(self.get_parameter('friction').value)
        self.scaling = np.array(self.get_parameter('torque_scaling').value)

        # --- 3. LOAD ROBOT MODEL ---
        urdf_path = '/workspaces/ros2_ws/install/open_manipulator_x_description/share/open_manipulator_x_description/urdf/open_manipulator_x.urdf'
        try:
            with open(urdf_path, 'r') as file:
                xml_string = file.read()
                if '<robot>' in xml_string: 
                    xml_string = xml_string.replace('<robot>', '<robot name="open_manipulator_x">')
            self.setup_kdl(xml_string)
            self.get_logger().info("✅ Robot Model Loaded")
        except Exception as e:
            self.get_logger().error(f"❌ Model Load Failed: {e}")
            return

        # --- 4. COMMUNICATION ---
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joint_callback, 10)
        self.pub_torques = self.create_publisher(Float64MultiArray, '/gravity_compensation_torques', 10)
        self.pub_viz = self.create_publisher(MarkerArray, '/impedance_viz', 10)

        self.current_joints = None
        self.current_vels = None
        self.start_time = time.time()
        self.create_timer(0.01, self.control_loop) # 100Hz Loop

    def setup_kdl(self, xml_string):
        robot = URDF.from_xml_string(xml_string)
        self.chain = PyKDL.Chain()
        link_map = {l.name: l for l in robot.links}
        joint_map = {j.name: j for j in robot.joints}
        chain_seq = [('link1', 'joint1', 'link2'), ('link2', 'joint2', 'link3'), 
                     ('link3', 'joint3', 'link4'), ('link4', 'joint4', 'link5')]

        for _, jnt, child in chain_seq:
            if jnt not in joint_map: continue
            j_data, l_data = joint_map[jnt], link_map[child]
            kdl_j = PyKDL.Joint(PyKDL.Joint.RotZ)
            fr = PyKDL.Frame(PyKDL.Rotation.RPY(*j_data.origin.rpy), PyKDL.Vector(*j_data.origin.xyz))
            inertia = PyKDL.RotationalInertia(l_data.inertial.inertia.ixx, l_data.inertial.inertia.iyy, l_data.inertial.inertia.izz)
            seg = PyKDL.Segment(child, kdl_j, fr, PyKDL.RigidBodyInertia(l_data.inertial.mass, PyKDL.Vector(*l_data.inertial.origin.xyz), inertia))
            self.chain.addSegment(seg)

        self.dyn_solver = PyKDL.ChainDynParam(self.chain, PyKDL.Vector(0, 0, -9.81))
        self.fk_solver = PyKDL.ChainFkSolverPos_recursive(self.chain)
        self.jac_solver = PyKDL.ChainJntToJacSolver(self.chain)

    def joint_callback(self, msg):
        if len(msg.position) < 4: return
        self.current_joints = PyKDL.JntArray(4)
        self.current_vels = PyKDL.JntArray(4)
        for i in range(4):
            self.current_joints[i] = msg.position[i]
            if len(msg.velocity) >= 4: self.current_vels[i] = msg.velocity[i]

    def control_loop(self):
        if self.current_joints is None or not hasattr(self, 'chain'): return
        
        t = time.time() - self.start_time
        
        # --- TRAJECTORY GENERATION (Linear Interpolation) ---
        # Matches MuJoCo: (1-a)*Start + a*End
        # alpha = min(t / self.duration, 1.0)
        # 1. Trajectory (Looping: Start -> End -> Start ...)
        # This creates a value that goes 0.0 -> 1.0 -> 0.0 over and over
        period = self.duration * 2
        phase = t % period
        
        if phase < self.duration:
            # Going Forward (0 -> 1)
            alpha = phase / self.duration
        else:
            # Going Backward (1 -> 0)
            alpha = 2.0 - (phase / self.duration)
        
        target_pos = (1.0 - alpha) * self.p_start + alpha * self.p_end
        
        # --- FORWARD KINEMATICS ---
        current_frame = PyKDL.Frame()
        self.fk_solver.JntToCart(self.current_joints, current_frame)
        curr_p = np.array([current_frame.p.x(), current_frame.p.y(), current_frame.p.z()])
        
        # --- JACOBIAN ---
        J_kdl = PyKDL.Jacobian(4)
        self.jac_solver.JntToJac(self.current_joints, J_kdl)
        J = np.zeros((6, 4))
        for i in range(6):
            for j in range(4): J[i, j] = J_kdl[i, j]

        # --- CARTESIAN VELOCITY ---
        q_dot = np.array([self.current_vels[i] for i in range(4)])
        x_dot = J @ q_dot

        # --- CARTESIAN ERROR ---
        target_frame = PyKDL.Frame(PyKDL.Rotation.Identity(), PyKDL.Vector(*target_pos))
        error_kdl = PyKDL.diff(current_frame, target_frame)
        x_err = np.array([error_kdl[i] for i in range(6)])

        # --- IMPEDANCE CONTROL LAW ---
        # F = K * (X_des - X) - D * (X_dot)
        F_cart = (self.K * x_err) - (self.D * x_dot)

        # --- TORQUE CONVERSION ---
        tau_impedance = J.T @ F_cart

        # --- GRAVITY COMPENSATION ---
        tau_grav_kdl = PyKDL.JntArray(4)
        self.dyn_solver.JntToGravity(self.current_joints, tau_grav_kdl)
        tau_grav = np.array([tau_grav_kdl[i] for i in range(4)])

        # --- FINAL SUM ---
        # Total = Impedance + Gravity + Friction
        tau_total = tau_impedance + tau_grav + (self.friction * q_dot)
        tau_total = tau_total * self.scaling

        # Publish
        msg = Float64MultiArray(data=tau_total.tolist())
        self.pub_torques.publish(msg)
        self.publish_viz(curr_p, target_pos)

        if int(t*10)%20==0:
            self.get_logger().info(
                f"Time={t:.2f}s | Target Y={target_pos[1]:.2f} | Torque J2={tau_total[1]:.2f}"
            )

    def publish_viz(self, p_curr, p_targ):
        marker_array = MarkerArray()
        # Start(Green), End(Red), Target(Blue), Current(Yellow)
        marker_array.markers.append(self.create_sphere(0, self.p_start, [0,1,0]))
        marker_array.markers.append(self.create_sphere(1, self.p_end,   [1,0,0]))
        marker_array.markers.append(self.create_sphere(2, p_targ,       [0,0,1]))
        marker_array.markers.append(self.create_sphere(3, p_curr,       [1,1,0], 0.02))
        self.pub_viz.publish(marker_array)

    def create_sphere(self, id, pos, color, scale=0.03):
        m = Marker()
        m.header.frame_id = "link1"; m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "imp"; m.id = id; m.type = Marker.SPHERE; m.action = Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = scale
        m.color.a = 1.0; m.color.r = float(color[0]); m.color.g = float(color[1]); m.color.b = float(color[2])
        m.pose.position.x = float(pos[0]); m.pose.position.y = float(pos[1]); m.pose.position.z = float(pos[2])
        return m

def main(args=None):
    rclpy.init(args=args)
    node = AnisotropicImpedanceTracker()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()