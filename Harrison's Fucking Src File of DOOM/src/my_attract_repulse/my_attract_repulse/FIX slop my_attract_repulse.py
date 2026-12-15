#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.duration import Duration
import numpy as np

# Imports for QoS settings
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

def normalize_angle(angle):
    """
    Normalize an angle to the range [-π, π).
    
    This function ensures angles are always in the standard range, which is
    important when working with LiDAR data where angles can wrap around.
    For example, an angle of 3π/2 becomes -π/2.
    
    Parameters:
        angle: Input angle in radians (can be any value)
    
    Returns:
        Normalized angle in the range [-π, π)
    """
    # The formula: (angle + π) % (2π) - π
    # This shifts the angle by π, takes modulo 2π, then shifts back
    # This ensures the result is always in [-π, π)
    return (angle + np.pi) % (2.0 * np.pi) - np.pi

class MyAttractRepulse(Node):
    def __init__(self):
        super().__init__('my_attract_repulse')

        # Define a QoS profile with BEST_EFFORT reliability
        # QoS (Quality of Service) settings control how messages are delivered
        # BEST_EFFORT means messages may be dropped if the system is busy
        # This is appropriate for odometry data where real-time performance is more
        # important than guaranteed delivery of every message
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,  # Keep only the last N messages
            depth=10,  # Keep the last 10 messages in the queue
            reliability=QoSReliabilityPolicy.BEST_EFFORT  # Allow message loss for speed
        )

        # Publisher for velocity commands
        self.cmd_vel_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)

        # Subscriber for odometry data with BEST_EFFORT QoS
        self.odom_sub = self.create_subscription(
            Odometry,
            'odom',
            self.callback_odom,
            qos_profile
        )

        # Initialize position variables to None
        # These will be set when we receive the first odometry message
        self.x = None   # X position in meters
        self.y = None   # Y position in meters
        self.yaw = None # Orientation angle in radians

        # Wait for the first odometry message to be received
        # This is important because we need initial position data before we can
        # calculate movements. Without this wait, the control methods would fail
        # because they depend on knowing the starting position.
        while self.x is None or self.y is None or self.yaw is None:
            # Process callbacks to receive the odometry message
            rclpy.spin_once(self, timeout_sec=0.1)
        
        # Initialize minimum distance variables for each sector
        # FIX: moved above create_subscription so a scan arriving can't be overwritten by None
        self.min_distance = None
        self.min_distance_angle = None

        # Subscriber for LiDAR scan data
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.callback_scan, qos_profile)

        # FIX: wait for the first scan too, otherwise go_to() divides by None
        while self.min_distance is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        
        '''
        self.right_min = None
        self.left_min = None
        '''
        

    def callback_odom(self, msg):
        """
        Callback function that is called whenever a new odometry message is received.
        
        Odometry provides the robot's estimated position and orientation based on
        wheel encoders and other sensors. This callback updates our knowledge of
        where the robot currently is.
        
        Parameters:
            msg: Odometry message containing pose (position + orientation) information
        """
        # Extract the X coordinate from the odometry message
        # The message structure is: msg.pose.pose.position.x
        self.x = msg.pose.pose.position.x
        # Extract the Y coordinate
        self.y = msg.pose.pose.position.y
        # Extract the yaw (rotation around Z-axis) from the quaternion
        # Quaternions are used to represent 3D rotations, but we only need the yaw angle
        self.yaw = self.get_yaw_from_quaternion(msg.pose.pose.orientation)
        
    def callback_scan(self, data):
        """
          -  Front sector: -15° to +15°     ( -0.26 rad to +0.26 rad )
          -  Right sector: -180° to -15°    ( -3.14 rad to -0.26 rad )
          -  Left sector:  +15° to +180°    ( +0.26 rad to +3.14 rad )
        """

        # Sector boundaries in the shifted coordinate system
        min_angle = np.deg2rad(-180)   # -180°
        max_angle = np.deg2rad(180)    # +180°
        '''
        right_min_angle = -np.pi            # -180°
        right_max_angle = np.deg2rad(-15)   # -15°
        left_min_angle  = np.deg2rad(15)    # +15°
        left_max_angle  = np.pi             # +180°
        '''
        
        # Initialize minimum distances with sensor's maximum range
        min_distance = data.range_max # might need to change this to infinity
        min_distance_angle = 0.0  # FIX: was never defined (NameError at the end of this function)
        # FIX: the old commented-out blocks below were at the wrong indentation
        # (tabs / column 0), which broke the function. Re-indented, content unchanged.
        '''
        right_min = data.range_max
        left_min  = data.range_max
        '''
        '''
        angle_of_min_distance = 0
        while angle <= 360:
                if blah < min_distance:
                        min_distance = blah
                        angle_of_min_distance = angle
                angle += 0.01
        '''
        '''
        # Iterate through each distance reading and calculate shifted angle
        angle = data.angle_min
        for r in data.ranges:
            # Skip invalid readings
            if r == 0.0 or r < data.range_min:
                angle += data.angle_increment
                continue

            # Shift angle by +π/2 so that "front" is 0 in the code
            # LiDAR sensors typically have 0° at the back or side, so we rotate
            # the coordinate system to make the front of the robot 0°
            # shifted_angle = angle + np.pi / 2 # NOT NEEDED BECAUSE MY 0 degree is front
            shifted_angle = angle
            # Normalize to ensure the angle is in [-π, π)
            shifted_angle = normalize_angle(shifted_angle)

            # Check which sector the shifted angle belongs to
            if min_angle <= shifted_angle <= max_angle:
                # Front sector
                if r < min_distance:
                    min_distance = r
            elif right_min_angle <= shifted_angle < right_max_angle:
                # Right sector
                if r < right_min:
                    right_min = r
            elif left_min_angle < shifted_angle <= left_max_angle:
                # Left sector
                if r < left_min:
                    left_min = r

            angle += data.angle_increment
        '''

        # Iterate through each distance reading and calculate shifted angle
        angle = data.angle_min
        for r in data.ranges:
            # Skip invalid readings
            if r == 0.0 or r < data.range_min:
                angle += data.angle_increment
                continue

            # Shift angle by +π/2 so that "front" is 0 in the code
            # LiDAR sensors typically have 0° at the back or side, so we rotate
            # the coordinate system to make the front of the robot 0°
            # shifted_angle = angle + np.pi / 2 # NOT NEEDED BECAUSE MY 0 degree is front
            shifted_angle = angle
            # Normalize to ensure the angle is in [-π, π)
            shifted_angle = normalize_angle(shifted_angle)

            # Check which sector the shifted angle belongs to
            if min_angle <= shifted_angle <= max_angle:
                # Front sector
                if r < min_distance:
                    min_distance = r
                    min_distance_angle = shifted_angle  # FIX: was "min_angle = ...", which overwrote the sector bound

            angle += data.angle_increment



        # Save results for use in go_to()
        self.min_distance = min_distance
        self.min_distance_angle = min_distance_angle
        
        '''
        self.right_min = right_min
        self.left_min  = left_min
        '''
        
        ## Debug log
        #self.get_logger().info(
        #    f"Minimum Distance: {min_distance:.2f} m"
        #)
        
    def get_yaw_from_quaternion(self, quaternion):
        """
        Convert quaternion to Euler angles (roll, pitch, yaw)
        Source https://automaticaddison.com/how-to-convert-a-quaternion-into-euler-angles-in-python
        For a mobile robot moving on a flat surface, we only need the yaw angle
        (rotation around the vertical Z-axis), which tells us which direction
        the robot is facing.
        
        Parameters: quaternion: Quaternion object with x, y, z, w components
        
        Returns: yaw: Rotation angle around Z-axis in radians [0 to 2π]
        """
        
        roll = math.atan2(2.0*(quaternion.w*quaternion.x + quaternion.y*quaternion.z), 1.0 - 2.0*(quaternion.x*quaternion.x + quaternion.y*quaternion.y))
        tmp = 2.0*(quaternion.w*quaternion.y - quaternion.z*quaternion.x)
        if tmp > 1.0:
            tmp = 1.0
        elif tmp < -1.0:
            tmp = -1.0
        pitch = math.asin(tmp)
        yaw = math.atan2(2.0*(quaternion.w*quaternion.z + quaternion.x*quaternion.y), 1.0 - 2.0*(quaternion.y*quaternion.y + quaternion.z*quaternion.z))
        
        return yaw
        
    def go_to(self, x_target, y_target, kp_linear = 1, kp_rotation = 1):
        """
        Use P control.
        First, rotate to correct angle.
        Then, move forward.
        Avoid if obstacle.
        
        Parameters:
            x_target, y_target: Target position
            kp_linear, kp_rotation: P control
        """
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'odom'
        
        # Record the starting position and orientation
        x0 = self.x
        y0 = self.y
        yaw0 = self.yaw
        
        # Go to target
        while np.sqrt((x_target - self.x)**2 + (y_target - self.y)**2) > 0.1: # 0.1 error tolerance. means: while not at target location
        
            threshold = 1.0 # minimum distance to obstacle
            
            min_distance = self.min_distance
            min_distance_angle = self.min_distance_angle
            Kr = 1 # repulsive force constant that needs tuning
            Ka = 1 # attractive force constant that needs tuning
            
            # FIX: threshold was defined but never used, so obstacles repelled from any distance.
            # Magnitude now follows slide 10: 0 beyond threshold, (1/d - 1/threshold)^2 inside it.
            if min_distance > threshold:
                repulsive_force_magnitude = 0.0
            else:
                repulsive_force_magnitude = Kr*(1.0/min_distance - 1.0/threshold)**2
            # FIX: sin/cos were undefined (use np.), x/y were swapped (x = cos, y = sin),
            # and the LiDAR angle is in the robot frame, so add self.yaw to get the world frame.
            # The minus sign keeps the force pointing away from the obstacle.
            obstacle_angle_world = self.yaw + min_distance_angle
            repulsive_force_vector_x = -repulsive_force_magnitude*np.cos(obstacle_angle_world)
            repulsive_force_vector_y = -repulsive_force_magnitude*np.sin(obstacle_angle_world)
            
            
            x_distance_to_target = x_target - self.x  # FIX: indentation (tab -> spaces)
            y_distance_to_target = y_target - self.y
            # FIX: used the absolute target coordinates instead of the distance from the robot
            min_distance_to_target = np.sqrt((x_distance_to_target**2) + (y_distance_to_target**2))
            attractive_force_magnitude = Ka/min_distance_to_target
            # FIX: direction was sin/cos of a distance; it must be the angle from robot to target
            target_angle = math.atan2(y_distance_to_target, x_distance_to_target)
            attractive_force_vector_x = attractive_force_magnitude*np.cos(target_angle)
            attractive_force_vector_y = attractive_force_magnitude*np.sin(target_angle)
            
            resultant_force_x = attractive_force_vector_x + repulsive_force_vector_x
            resultant_force_y = attractive_force_vector_y + repulsive_force_vector_y
            # FIX: arccos(y/x) is not the vector angle; atan2(y, x) is
            resultant_angle = math.atan2(resultant_force_y, resultant_force_x)
            
            # rotate to the angle we want
            # FIX: was an inner while loop that never published or spun, so it looped forever.
            # Now one P-control step per loop, then publish + spin_once (slide 12: recompute every time step).
            error_rotation = normalize_angle(resultant_angle - self.yaw)  # FIX: wrap so it turns the short way
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            # FIX: linear.x was a fixed 1 even when facing the wrong way; now slows down when the
            # heading error is large and stops forward motion if facing more than 90° away.
            twist_msg.twist.linear.x = min(kp_linear*min_distance_to_target, 0.5)*max(np.cos(error_rotation), 0.0)
            twist_msg.twist.linear.y = 0.0
            twist_msg.twist.linear.z = 0.0
            twist_msg.twist.angular.x = 0.0
            twist_msg.twist.angular.y = 0.0
            twist_msg.twist.angular.z = kp_rotation*error_rotation
            self.cmd_vel_pub.publish(twist_msg)
            rclpy.spin_once(self, timeout_sec=0.1)
            
            '''
            # Rotate first
            target_angle = math.atan2((y_target - self.y),( x_target - self.x))
            while abs(target_angle - self.yaw) > 0.01: # 0.01 error tolerance (less than 1 degree)
                error_rotation = target_angle - self.yaw
                twist_msg.twist.linear.x = 0.0
                twist_msg.twist.linear.y = 0.0
                twist_msg.twist.linear.z = 0.0
                twist_msg.twist.angular.x = 0.0
                twist_msg.twist.angular.y = 0.0
                twist_msg.twist.angular.z = kp_rotation*error_rotation #negative is clockwise
                # Publish the velocity command
                self.cmd_vel_pub.publish(twist_msg)
                # Process callbacks to update position from odometry
                rclpy.spin_once(self, timeout_sec=0.1)
            
            if self.min_distance is not None and self.min_distance > threshold: # no obstacle
                error_linear = np.sqrt((x_target - self.x)**2 + (y_target - self.y)**2)
                twist_msg.twist.linear.x = kp_linear*error_linear # move towards target
                twist_msg.twist.linear.y = 0.0
                twist_msg.twist.linear.z = 0.0
                twist_msg.twist.angular.x = 0.0
                twist_msg.twist.angular.y = 0.0
                twist_msg.twist.angular.z = 0.0
                # Publish the velocity command
                self.cmd_vel_pub.publish(twist_msg)
                # Process callbacks to update position from odometry
                rclpy.spin_once(self, timeout_sec=0.1)
            
            elif self.min_distance is not None and self.min_distance < threshold: # obstacle in front
                end_time = self.get_clock().now() + Duration(seconds=2)
                while self.get_clock().now() < end_time:
                    twist_msg.twist.linear.x = 0.0
                    twist_msg.twist.linear.y = 0.0
                    twist_msg.twist.linear.z = 0.0
                    twist_msg.twist.angular.x = 0.0
                    twist_msg.twist.angular.y = 0.0
                    twist_msg.twist.angular.z = 0.5 # rotate away from obstacle
                    # Publish the velocity command
                    self.cmd_vel_pub.publish(twist_msg)
                    # Process callbacks to update position from odometry
                    rclpy.spin_once(self, timeout_sec=0.1)
                
                end_time = self.get_clock().now() + Duration(seconds=2)
                while self.get_clock().now() < end_time:
                    twist_msg.twist.linear.x = 0.5 # move forward
                    twist_msg.twist.linear.y = 0.0
                    twist_msg.twist.linear.z = 0.0
                    twist_msg.twist.angular.x = 0.0
                    twist_msg.twist.angular.y = 0.0
                    twist_msg.twist.angular.z = 0.0
                    # Publish the velocity command
                    self.cmd_vel_pub.publish(twist_msg)
                    # Process callbacks to update position from odometry
                    rclpy.spin_once(self, timeout_sec=0.1)
            '''

        # Stop when we've reached the target distance
        self.stop()
    
    def stop(self):
        """Stop the robot by publishing zero velocities."""
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.header.frame_id = 'odom'
        twist_msg.twist.linear.x = 0.0
        twist_msg.twist.linear.y = 0.0
        twist_msg.twist.linear.z = 0.0
        twist_msg.twist.angular.x = 0.0
        twist_msg.twist.angular.y = 0.0
        twist_msg.twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist_msg)

def main(args=None):
    rclpy.init(args=args)
    my_attract_repulse = MyAttractRepulse()

    try:
        # Example movement: Go to x = 10.0, y = 1.0
        my_attract_repulse.go_to(10.0, 1.0)

    finally:
        my_attract_repulse.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
