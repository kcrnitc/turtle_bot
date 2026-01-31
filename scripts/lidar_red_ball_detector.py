#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import math

class LidarRedBallDetector(Node):
    def __init__(self):
        super().__init__('lidar_red_ball_detector')
        
        # Initialize CV bridge
        self.bridge = CvBridge()
        
        # Publishers and Subscribers
        self.image_subscription = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )
        
        self.scan_subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        
        self.cmd_vel_publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        
        # Simple state variables
        self.ball_detected = False
        self.ball_angle = 0.0
        self.ball_distance = 0.0
        self.image_width = 640
        
        # LiDAR data
        self.laser_data = None
        self.laser_angle_min = 0.0
        self.laser_angle_increment = 0.0
        
        # Red color detection
        self.lower_red1 = np.array([0, 50, 50])
        self.upper_red1 = np.array([10, 255, 255])
        self.lower_red2 = np.array([170, 50, 50])
        self.upper_red2 = np.array([180, 255, 255])
        
        # Simple control parameters
        self.rotation_speed = 0.5
        self.linear_speed = 0.2
        self.min_ball_area = 300
        self.stop_distance = 0.5  # Stop when closer than 0.5m
        self.camera_fov = 1.2  # radians

        self.get_logger().info("🚀 Simple Ball Detector started!")
        self.get_logger().info("🎯 Will stop when distance < 0.5m")

    def scan_callback(self, msg):
        """Process LiDAR scan data"""
        self.laser_data = msg.ranges
        self.laser_angle_min = msg.angle_min
        self.laser_angle_increment = msg.angle_increment

    def image_callback(self, msg):
        """Process camera image for red ball detection"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            self.detect_red_ball(cv_image)
        except Exception as e:
            self.get_logger().error(f"Image processing error: {e}")

    def detect_red_ball(self, image):
        """Detect red ball and calculate angle to it"""
        # Convert BGR to HSV
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        
        # Create mask for red color
        mask1 = cv2.inRange(hsv, self.lower_red1, self.upper_red1)
        mask2 = cv2.inRange(hsv, self.lower_red2, self.upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)
        
        # Find contours
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        if contours:
            # Find largest contour
            largest_contour = max(contours, key=cv2.contourArea)
            area = cv2.contourArea(largest_contour)
            
            if area > self.min_ball_area:
                # Calculate centroid
                M = cv2.moments(largest_contour)
                if M['m00'] != 0:
                    cx = int(M['m10'] / M['m00'])
                    
                    # Calculate angle to ball
                    pixel_offset = cx - (self.image_width / 2)
                    angle_per_pixel = self.camera_fov / self.image_width
                    self.ball_angle = -pixel_offset * angle_per_pixel
                    
                    # Get distance from LiDAR
                    self.ball_distance = self.get_distance_to_ball()
                    self.ball_detected = True
                    
                    # Debug info
                    self.get_logger().info(f"🎯 Ball: Angle={math.degrees(self.ball_angle):.1f}°, Distance={self.ball_distance:.2f}m, Area={area:.0f}")
                    return
        
        self.ball_detected = False

    def get_distance_to_ball(self):
        """Get distance to ball using LiDAR"""
        if not self.laser_data or self.laser_angle_increment == 0.0:
            return 0.0
        
        # Convert angle to LiDAR index
        # ball_angle is in camera frame, we need to convert it properly
        lidar_angle = self.ball_angle  # Assuming camera and lidar are aligned
        
        # Calculate index in the laser scan array
        index = int((lidar_angle - self.laser_angle_min) / self.laser_angle_increment)
        
        # Clamp index to valid range
        if index < 0 or index >= len(self.laser_data):
            # Ball is outside LiDAR field of view, check nearby ranges
            if index < 0:
                index = 0
            else:
                index = len(self.laser_data) - 1
        
        # Get distance with averaging around the target angle
        distances = []
        search_range = 5  # Search ±5 indices around target
        for i in range(max(0, index - search_range), min(len(self.laser_data), index + search_range + 1)):
            distance = self.laser_data[i]
            # Filter out invalid readings (too close, too far, or inf/nan)
            if 0.1 <= distance <= 10.0 and not math.isinf(distance) and not math.isnan(distance):
                distances.append(distance)
        
        if distances:
            # Return the minimum valid distance (closest obstacle)
            return min(distances)
        else:
            # No valid readings found, try a wider search
            for distance in self.laser_data:
                if 0.1 <= distance <= 10.0 and not math.isinf(distance) and not math.isnan(distance):
                    return distance
            return 0.0

    def control_loop(self):
        """Simple control logic"""
        cmd = Twist()
        
        if self.ball_detected:
            # Check if close enough to stop
            if self.ball_distance > 0 and self.ball_distance <= self.stop_distance:
                # STOP - reached target distance
                cmd.linear.x = 0.0
                cmd.angular.z = 0.0
                self.get_logger().info(f"� STOPPED! Distance: {self.ball_distance:.2f}m <= {self.stop_distance}m")
                
            elif abs(self.ball_angle) > 0.5:
                # Turn towards ball
                cmd.angular.z = 1.0 * self.ball_angle
                cmd.linear.x = 0.0
                self.get_logger().info(f"🔄 Turning to ball (angle: {self.ball_angle:.2f})")
                
            else:
                # Move towards ball
                cmd.linear.x = self.linear_speed
                cmd.angular.z = 0.3 * self.ball_angle  # Small correction
                self.get_logger().info(f"🏃 Moving to ball (angle: {self.ball_angle:.2f}, distance: {self.ball_distance:.2f}m)")
        else:
            # Search for ball by rotating
            cmd.angular.z = self.rotation_speed
            self.get_logger().info("🔍 Searching for ball")
            
        self.cmd_vel_publisher.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    
    detector = LidarRedBallDetector()
    
    # Create timer for control loop
    timer_period = 0.1  # 10 Hz
    timer = detector.create_timer(timer_period, detector.control_loop)
    
    try:
        rclpy.spin(detector)
    except KeyboardInterrupt:
        detector.get_logger().info("🛑 Shutting down LiDAR Red Ball Detector")
    finally:
        # Stop the robot
        stop_cmd = Twist()
        detector.cmd_vel_publisher.publish(stop_cmd)
        detector.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
