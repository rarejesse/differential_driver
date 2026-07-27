#! /usr/bin/env python3
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
import tf2_ros
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Twist, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from turtlesim.srv import TeleportAbsolute, Spawn
from turtlesim.msg import Pose




class DifferentialDriver(Node):
    def __init__(self):
        super().__init__('differential_driver')
        self.get_logger().info('Differential Driver node started...')

        #Get parameters for the robot geometry
        self.declare_parameter('rpm_left', 1.0)
        self.declare_parameter('rpm_right', 2.0)
        self.declare_parameter('wheel_radius', 0.1)
        self.declare_parameter('wheel_base', 0.5)
        self.declare_parameter('initial_state', [0.0, 0.0, 0.0, 0.0, 0.0])  
        self.declare_parameter('update_rate', 10.0)  # State update rate in Hz


        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.wheel_base = self.get_parameter('wheel_base').get_parameter_value().double_value
        self.rpm_left = self.get_parameter('rpm_left').get_parameter_value().double_value
        self.rpm_right = self.get_parameter('rpm_right').get_parameter_value().double_value
        self.initial_state = np.array(self.get_parameter('initial_state').get_parameter_value().double_array_value)

        #make transform broadcaster to publish the state of the robot
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        #make marker publisher to render mesh of the robot in rviz
        self.marker_pub = self.create_publisher(Marker, 'robot_marker', 10)
    
        #initialize a marker for robot mesh
        self.robot_marker = Marker()
        self.robot_marker.header.frame_id = "body"
        self.robot_marker.type = Marker.MESH_RESOURCE
        self.robot_marker.action = Marker.ADD

        #scale of the mesh needs to change based on wheel base parameter
        self.robot_marker.scale.x = 0.005
        self.robot_marker.scale.y = 0.005
        self.robot_marker.scale.z = 0.005
        self.robot_marker.pose.position.x = 0.23
        self.robot_marker.pose.position.z = -self.wheel_radius-0.02
        self.robot_marker.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.5)

        # https://grabcad.com/library/tag/differential%20robot?page=1&time=all_time&sort=recent&query=differential%20drive
        self.robot_marker.mesh_resource = "package://differential_driver/config/robot.stl"


        #make timer to query the parameter server every 0.5 s
        self.create_timer(0.25, self.get_parameters_callback)

        update_rate = self.get_parameter('update_rate').get_parameter_value().double_value
        self.create_timer(1.0 / update_rate, self.update_state)   
        self.create_timer(1.0 / update_rate, self.publish_transforms)
        self.create_timer(1.0, self.publish_marker) #publish marker at 1 Hz


        # define phi_left and phi_right as the left and right wheel angles
        # include these in the state for better visualization of the robot in rviz
        self.state = np.array(self.initial_state)  # global state = x, y, theta, phi_left phi_right

        #inputs 
        self.v_bx = 0.0  # body frame x-velocity (forward velocity), the y-velocity is always zero 
        self.omega = 0.0  # angular velocity

        self.initial_time = self.get_clock().now().nanoseconds * 1e-9
        self.time_now = self.initial_time

    def get_parameters_callback(self):
        # query the parameter server every 0.5 s 
        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.wheel_base = self.get_parameter('wheel_base').get_parameter_value().double_value
        self.rpm_left = self.get_parameter('rpm_left').get_parameter_value().double_value
        self.rpm_right = self.get_parameter('rpm_right').get_parameter_value().double_value
        self.initial_state = self.get_parameter('initial_state').get_parameter_value().double_array_value


    def get_velocities(self, wheel_radius, wheel_base, rpm_left, rpm_right):
        omega_left = self.rpm_to_rad_per_sec(rpm_left)
        omega_right = self.rpm_to_rad_per_sec(rpm_right)

        # Calculate forward velocity (v_bx) using the differential drive kinematics
        v_bx = wheel_radius * (omega_left + omega_right) / 2.0

        # Calculate angular velocity (omega) using the differential drive kinematics
        omega = wheel_radius * (omega_right - omega_left) / wheel_base
        return v_bx, omega

    def rpm_to_rad_per_sec(self, rpm):
        #Convert RPM to radians per second
        return rpm * 2 * np.pi / 60.0
    

    def update_state(self):
        self.time_prev = self.time_now
        self.time_now = self.get_clock().now().nanoseconds * 1e-9
        dt = self.time_now - self.time_prev

        #get the current state
        x, y, theta, phi_left, phi_right = self.state

        #get inputs
        wheel_radius, wheel_base = self.wheel_radius, self.wheel_base
        rpm_left, rpm_right = self.rpm_left, self.rpm_right

        #compute velocities and update the state
        v_bx, omega = self.get_velocities(wheel_radius, wheel_base, rpm_left, rpm_right)

        # update the state
        x += v_bx * np.cos(theta) * dt  # x position
        y += v_bx * np.sin(theta) * dt  # y position
        theta += omega * dt  # orientation
        phi_left += self.rpm_to_rad_per_sec(rpm_left) * dt
        phi_right += self.rpm_to_rad_per_sec(rpm_right) * dt
        self.state = np.array([x, y, theta, phi_left, phi_right])
        self.get_logger().info(f"params: wheel_radius={wheel_radius:.2f}, wheel_base={wheel_base:.2f}, rpm_left={rpm_left:.2f}, rpm_right={rpm_right:.2f}")
        self.get_logger().info(f"State : x={x:.2f}, y={y:.2f}, theta={np.rad2deg(theta):.2f}deg, phi_left={np.rad2deg(phi_left):.2f}deg, phi_right={np.rad2deg(phi_right):.2f}deg \n")


    def publish_transforms(self):
        x, y, theta, phi_left, phi_right = self.state

        # Publish the state as a transform
        body_tf_msg = TransformStamped()
        body_tf_msg.header.stamp = self.get_clock().now().to_msg()
        body_tf_msg.header.frame_id = 'world'
        body_tf_msg.child_frame_id = 'body'
        body_tf_msg.transform.translation.x = self.state[0]
        body_tf_msg.transform.translation.y = self.state[1]
        body_tf_msg.transform.translation.z = self.wheel_radius
        qx,qy,qz,qw = Rotation.from_euler('xyz', [0.0, 0.0, theta]).as_quat()
        body_tf_msg.transform.rotation.x = qx
        body_tf_msg.transform.rotation.y = qy
        body_tf_msg.transform.rotation.z = qz
        body_tf_msg.transform.rotation.w = qw


        left_wheel_tf_msg = TransformStamped()
        left_wheel_tf_msg.header.stamp = self.get_clock().now().to_msg()
        left_wheel_tf_msg.header.frame_id = 'body'
        left_wheel_tf_msg.child_frame_id = 'left_wheel'
        left_wheel_tf_msg.transform.translation.y = self.wheel_base / 2.0

        qx,qy,qz,qw = Rotation.from_euler('xyz', [0.0, phi_left, 0.0]).as_quat()
        left_wheel_tf_msg.transform.rotation.x = qx
        left_wheel_tf_msg.transform.rotation.y = qy
        left_wheel_tf_msg.transform.rotation.z = qz
        left_wheel_tf_msg.transform.rotation.w = qw


        right_wheel_tf_msg = TransformStamped()
        right_wheel_tf_msg.header.stamp = self.get_clock().now().to_msg()
        right_wheel_tf_msg.header.frame_id = 'body'
        right_wheel_tf_msg.child_frame_id = 'right_wheel'
        right_wheel_tf_msg.transform.translation.y = -self.wheel_base / 2.0 
        qx,qy,qz,qw = Rotation.from_euler('xyz', [0.0, phi_right, 0.0]).as_quat()
        right_wheel_tf_msg.transform.rotation.x = qx
        right_wheel_tf_msg.transform.rotation.y = qy
        right_wheel_tf_msg.transform.rotation.z = qz
        right_wheel_tf_msg.transform.rotation.w = qw
    
        #publish the transforms
        self.tf_broadcaster.sendTransform([body_tf_msg, left_wheel_tf_msg, right_wheel_tf_msg])
        self.robot_marker.header.stamp = self.get_clock().now().to_msg()
        self.marker_pub.publish(self.robot_marker)


    def publish_marker(self):
        pass
        # Publish the robot mesh marker
        


def main(args=None):
    rclpy.init(args=args)
    differential_driver = DifferentialDriver()
    rclpy.spin(differential_driver)
    differential_driver.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
