#!/usr/bin/env python3

"""
ROS2 Node to subscribe to PX4 VehicleOdometry and republish in ENU/FLU format.

PX4 typically publishes odometry in NED (North-East-Down) with FRD (Forward-Right-Down) body frame.
This node converts and republishes to ENU (East-North-Up) navigation frame
with FLU (Forward-Left-Up) body frame convention, which is the standard ROS convention.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import VehicleOdometry
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, Vector3, TransformStamped, PoseWithCovarianceStamped
from rosgraph_msgs.msg import Clock
import numpy as np
import quaternion
from tf2_ros import TransformBroadcaster

from px4_ros_republishers.utils.frame_conversions import (
    nedfrd2enufluRotation,
    ned2enuPosition,
    frd2fluAngVel
)


class OdometryRepublisher(Node):
    """
    Subscribes to PX4 VehicleOdometry and republishes as standard ROS Odometry in ENU/FLU format.
    """

    def __init__(self):
        super().__init__('odometry_republisher')
        
        # Store the latest clock time
        #TODO add a parameter to check is use_sim_time is enabled
        # If disabled, then just use node.time().now()
        self.current_time = None
        self.initial_pose_published = False
        
        # Configure QoS profile for PX4 communication
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # Subscriber to /clock topic
        self.clock_subscriber = self.create_subscription(
            Clock,
            '/clock',
            self.clock_callback,
            10
        )
        
        # Subscriber to PX4 VehicleOdometry
        self.odom_subscriber = self.create_subscription(
            VehicleOdometry,
            '/fmu/out/vehicle_odometry',
            self.odom_callback,
            qos_profile
        )
        
        # Publisher for converted odometry in NED/FLU format
        self.odom_publisher = self.create_publisher(
            Odometry,
            '/republisher/odom',
            10
        )
        
        # Publisher for rtabmap odometry
        self.rtabmap_odom_publisher = self.create_publisher(
            Odometry,
            '/rtabmap/odom',
            10
        )
        
        # Publisher for rtabmap initial pose
        self.rtabmap_initialpose_publisher = self.create_publisher(
            PoseWithCovarianceStamped,
            '/rtabmap/initialpose',
            10
        )
        
        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)
        
        self.get_logger().info('Odometry Republisher Node Started')
        self.get_logger().info('Subscribing to: /fmu/out/vehicle_odometry')
        self.get_logger().info('Publishing to: /republisher/odom (ENU/FLU format)')
        self.get_logger().info('Publishing to: /rtabmap/odom (ENU/FLU format)')
        self.get_logger().info('Broadcasting TF: start_point -> odom_link')

    def clock_callback(self, msg):
        """
        Callback for /clock messages.
        Stores the latest simulation time.
        """
        self.current_time = msg.clock

    def odom_callback(self, msg):
        """
        Callback for PX4 VehicleOdometry messages.
        Converts and republishes in ENU/FLU format (standard ROS convention).
        """
        # Create standard ROS Odometry message
        odom_msg = Odometry()
        
        # Set header with clock time if available, otherwise use system time
        if self.current_time is not None:
            odom_msg.header.stamp = self.current_time
        else:
            odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'world'  # ENU world frame
        odom_msg.child_frame_id = 'base_link'
        # Convert position from NED to ENU
        if msg.pose_frame == VehicleOdometry.POSE_FRAME_NED:
            # Convert NED to ENU
            pos_ned = np.array([msg.position[0], msg.position[1], msg.position[2]])
            pos_enu = ned2enuPosition(pos_ned)
            # print(pos_enu)
            odom_msg.pose.pose.position.x = float(pos_enu[0])
            odom_msg.pose.pose.position.y = float(pos_enu[1])
            odom_msg.pose.pose.position.z = float(pos_enu[2])
        elif msg.pose_frame == VehicleOdometry.POSE_FRAME_FRD:
            # FRD frame position is same as NED for position
            pos_ned = np.array([msg.position[0], msg.position[1], msg.position[2]])
            pos_enu = ned2enuPosition(pos_ned)
            odom_msg.pose.pose.position.x = float(pos_enu[0])
            odom_msg.pose.pose.position.y = float(pos_enu[1])
            odom_msg.pose.pose.position.z = float(pos_enu[2])
        else:
            self.get_logger().warn(f'Unknown pose frame: {msg.pose_frame}')
            return
        
        # Convert orientation quaternion from NED-FRD to ENU-FLU
        # PX4 uses [w, x, y, z] (Hamiltonian convention)
        q_ned_frd = quaternion.quaternion(msg.q[0], msg.q[1], msg.q[2], msg.q[3])
        q_enu_flu = nedfrd2enufluRotation(q_ned_frd)
        
        odom_msg.pose.pose.orientation.w = float(q_enu_flu.w)
        odom_msg.pose.pose.orientation.x = float(q_enu_flu.x)
        odom_msg.pose.pose.orientation.y = float(q_enu_flu.y)
        odom_msg.pose.pose.orientation.z = float(q_enu_flu.z)
        
        # # Convert velocity based on velocity frame
        # vel = np.array(msg.velocity)
        # if msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_NED:
        #     # Convert NED velocity to ENU
        #     vel_enu = ned2enuPosition(vel)  # Same transformation as position
        #     odom_msg.twist.twist.linear.x = float(vel_enu[0])
        #     odom_msg.twist.twist.linear.y = float(vel_enu[1])
        #     odom_msg.twist.twist.linear.z = float(vel_enu[2])
        # elif msg.velocity_frame == VehicleOdometry.VELOCITY_FRAME_BODY_FRD:
        #     # Convert body FRD to body FLU
        #     vel_flu = frd2fluAngVel(vel)
        #     odom_msg.twist.twist.linear.x = float(vel_flu[0])
        #     odom_msg.twist.twist.linear.y = float(vel_flu[1])
        #     odom_msg.twist.twist.linear.z = float(vel_flu[2])
        # else:
        #     # Default: assume NED and convert to ENU
        #     vel_enu = ned2enuPosition(vel)
        #     odom_msg.twist.twist.linear.x = float(vel_enu[0])
        #     odom_msg.twist.twist.linear.y = float(vel_enu[1])
        #     odom_msg.twist.twist.linear.z = float(vel_enu[2])
        
        # Convert angular velocity from FRD to FLU body frame
        # ang_vel = np.array(msg.angular_velocity)
        # ang_vel_flu = frd2fluAngVel(ang_vel)
        # odom_msg.twist.twist.angular.x = float(ang_vel_flu[0])
        # odom_msg.twist.twist.angular.y = float(ang_vel_flu[1])
        # odom_msg.twist.twist.angular.z = float(ang_vel_flu[2])
        
        # # Convert covariances from NED to ENU
        # # Position covariance (6x6 matrix, row-major)
        # # Swap x and y variances for NED to ENU conversion
        pos_cov = np.zeros(36, dtype=np.float64)
        pos_cov[0] = float(msg.position_variance[1])   # East variance (was y/East in NED)
        pos_cov[7] = float(msg.position_variance[0])   # North variance (was x/North in NED)
        pos_cov[14] = float(msg.position_variance[2])  # Up variance (z flipped sign)
        odom_msg.pose.covariance = [float(x) for x in pos_cov]
        
        # Twist covariance (6x6 matrix, row-major)
        twist_cov = np.zeros(36, dtype=np.float64)
        twist_cov[0] = float(msg.velocity_variance[1])   # vEast variance
        twist_cov[7] = float(msg.velocity_variance[0])   # vNorth variance
        twist_cov[14] = float(msg.velocity_variance[2])  # vUp variance
        # Angular velocity variances from orientation variance
        twist_cov[21] = float(msg.orientation_variance[0])  # roll rate variance
        twist_cov[28] = float(msg.orientation_variance[1])  # pitch rate variance
        twist_cov[35] = float(msg.orientation_variance[2])  # yaw rate variance
        odom_msg.twist.covariance = [float(x) for x in twist_cov]
        
        # Publish the converted odometry
        self.odom_publisher.publish(odom_msg)
        self.rtabmap_odom_publisher.publish(odom_msg)
        
        # Publish initial pose to rtabmap on first callback only
        if not self.initial_pose_published:
            initial_pose_msg = PoseWithCovarianceStamped()
            initial_pose_msg.header = odom_msg.header
            initial_pose_msg.header.frame_id = "base_link"
            initial_pose_msg.pose.pose = odom_msg.pose.pose
            initial_pose_msg.pose.covariance = odom_msg.pose.covariance
            self.rtabmap_initialpose_publisher.publish(initial_pose_msg)
            self.initial_pose_published = True
            self.get_logger().info('Published initial pose to /rtabmap/initialpose')
        
        # Broadcast TF transform
        t = TransformStamped()
        # Use the same timestamp as the odometry message
        if self.current_time is not None:
            t.header.stamp = self.current_time
        else:
            # TODO: Add if statement with use_sim_time here
            t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = odom_msg.pose.pose.position.x
        t.transform.translation.y = odom_msg.pose.pose.position.y
        t.transform.translation.z = odom_msg.pose.pose.position.z
        
        t.transform.rotation.w = odom_msg.pose.pose.orientation.w
        t.transform.rotation.x = odom_msg.pose.pose.orientation.x
        t.transform.rotation.y = odom_msg.pose.pose.orientation.y
        t.transform.rotation.z = odom_msg.pose.pose.orientation.z
        
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    
    odometry_republisher = OdometryRepublisher()
    
    try:
        rclpy.spin(odometry_republisher)
    except KeyboardInterrupt:
        pass
    finally:
        odometry_republisher.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
