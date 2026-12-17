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
        # This matches the sensor topics and the newest reading is always the one used
        # Used for both odometry and the LiDAR subscriptions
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
        
        # Closest distance and its angle. They stay None until the first scan arrives
        # They're set before the subscription is created so a scan can't be overwritten
        self.min_distance = None
        self.min_distance_angle = None
        self.run_min_distance = float('inf')

        # Subscriber for LiDAR scan data
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.callback_scan, qos_profile)

        # Wait for the first scan so go_to never uses an empty distance
        while self.min_distance is None:
            rclpy.spin_once(self, timeout_sec=0.1)
        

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

        # Accept every angle from -180 to 180 degrees so all 360 readings are checked
        min_angle = np.deg2rad(-180)   # -180°
        max_angle = np.deg2rad(180)    # +180°
        
        # Start at the max range so any valid reading is smaller
        min_distance = data.range_max
        min_distance_angle = 0.0  # angle of the closest point, starts at 0 so it always has a value
        # Go through every reading and work out its angle
        angle = data.angle_min
        for r in data.ranges:
            # Skip invalid readings
            if r == 0.0 or r < data.range_min:
                angle += data.angle_increment
                continue

            # The LiDAR 0 degrees is the front of the robot so no shift is needed.
            shifted_angle = angle
            # Normalise angle to[-π, π)
            shifted_angle = normalize_angle(shifted_angle)

            # Keep the reading if it's closer than the current closest point
            if min_angle <= shifted_angle <= max_angle:
                if r < min_distance:
                    min_distance = r
                    min_distance_angle = shifted_angle  # save the angle of the closest point
            angle += data.angle_increment



        # Save results for use in go_to()
        self.min_distance = min_distance
        self.min_distance_angle = min_distance_angle
        ## Debug log
        #self.get_logger().info(
        #    f"Minimum Distance: {min_distance:.2f} m"
        #)
        self.run_min_distance = min(self.run_min_distance, min_distance)
    def get_yaw_from_quaternion(self, quaternion):
        """
        Convert quaternion to Euler angles (roll, pitch, yaw)
        Source https://automaticaddison.com/how-to-convert-a-quaternion-into-euler-angles-in-python
        For a mobile robot moving on a flat surface, we only need the yaw angle
        (rotation around the vertical Z-axis), which tells us which direction
        the robot is facing.
        
        Parameters: quaternion: Quaternion object with x, y, z, w components
        
        Returns: yaw: Rotation angle around Z-axis in radians [-π to π]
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
        prev_x = self.x
        prev_y = self.y
        
        path_length = 0.0
        start_time = self.get_clock().now()
        self.run_min_distance = self.min_distance
        
        # Go to target
        while np.sqrt((x_target - self.x)**2 + (y_target - self.y)**2) > 0.1: # 0.1 error tolerance. means: while not at target location
        
            threshold = 1.25 # influence distance, obstacles further away than this don't repel the robot
            Kr = 0.65   # weight of the repulsive force
            Ka = 1 # attractive force, constant magnitude
            min_distance = self.min_distance
            min_distance_angle = self.min_distance_angle
            
            # Repulsive force: 0 outside the influence distance, Kr*(1/d - 1/threshold)^2 inside it
            if min_distance > threshold:
                repulsive_force_magnitude = 0.0
            else:
                repulsive_force_magnitude = Kr*(1.0/min_distance - 1.0/threshold)**2
            # The LiDAR angle is relative to the robot so add the yaw to get the world direction
            # The minus sign makes the force point away from the obstacle
            obstacle_angle_world = self.yaw + min_distance_angle
            repulsive_force_vector_x = -repulsive_force_magnitude*np.cos(obstacle_angle_world)
            repulsive_force_vector_y = -repulsive_force_magnitude*np.sin(obstacle_angle_world)
            
            
            x_distance_to_target = x_target - self.x  # distance from the robot to the target in x
            y_distance_to_target = y_target - self.y
            # distance D from the robot to the target
            min_distance_to_target = np.sqrt((x_distance_to_target**2) + (y_distance_to_target**2))
            attractive_force_magnitude = Ka
            # angle from the robot to the target
            target_angle = math.atan2(y_distance_to_target, x_distance_to_target)
            attractive_force_vector_x = attractive_force_magnitude*np.cos(target_angle)
            attractive_force_vector_y = attractive_force_magnitude*np.sin(target_angle)
            # Resultant force F_c = F_a + F_r
            resultant_force_x = attractive_force_vector_x + repulsive_force_vector_x
            resultant_force_y = attractive_force_vector_y + repulsive_force_vector_y
            # atan2 gives the direction of F_c in all 4 quadrants
            resultant_angle = math.atan2(resultant_force_y, resultant_force_x)
            
            # Heading error, normalised so the robot turns the shorter way
            error_rotation = normalize_angle(resultant_angle - self.yaw) 
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            # Linear speed is proportional to the distance to the target and capped at 0.5 m/s
            # The cos term slows the robot when it isn't facing F_c and stops forward motion beyond 90 degrees.
            twist_msg.twist.linear.x = min(kp_linear*min_distance_to_target, 0.5)*max(np.cos(error_rotation), 0.0)
            twist_msg.twist.linear.y = 0.0
            twist_msg.twist.linear.z = 0.0
            twist_msg.twist.angular.x = 0.0
            twist_msg.twist.angular.y = 0.0
            twist_msg.twist.angular.z = kp_rotation*error_rotation
            self.cmd_vel_pub.publish(twist_msg)
            rclpy.spin_once(self, timeout_sec=0.1)

            path_length += np.hypot(self.x - prev_x, self.y - prev_y)
            prev_x = self.x
            prev_y = self.y
        # Stop when the robot is within 0.1m of the target
                # Stop when the robot is within 0.1m of the target
        self.stop()
        travel_time = (self.get_clock().now() - start_time).nanoseconds / 1e9

        return {
                    'time': travel_time,                     # time taken to reach the target (s)
                    'path_length': float(path_length),       # total distance travelled (m)
                    'min_clearance': float(self.run_min_distance),   # closest the robot body got to a cylinder (m)
                }
    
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
    print(f"{'Time (s)':>9} {'Path (m)':>9} {'Min dist (m)':>12} ", flush=True)
    my_attract_repulse = MyAttractRepulse()

    try:
        r = my_attract_repulse.go_to(8.0, 1.0)
    
    finally:
        my_attract_repulse.destroy_node()
        print(f"{r['time']:>9.2f} {r['path_length']:>9.2f} {r['min_clearance']:>12.3f}", flush=True)
        rclpy.shutdown()

if __name__ == '__main__':
    main()
