#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
import os
import time

class RedBallSpawner(Node):
    def __init__(self):
        super().__init__('red_ball_spawner')
        
        # Wait for Gazebo to be ready
        self.get_logger().info("Waiting for Gazebo to be ready...")
        time.sleep(5.0)
        
        # Create service client
        self.spawn_client = self.create_client(SpawnEntity, '/spawn_entity')
        
        # Wait for service
        while not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Spawn service not available, waiting...')
        
        # Spawn red balls
        self.spawn_red_balls()
    
    def create_red_ball_sdf(self, name, x, y, z, radius=0.15):
        """Create SDF content for a red ball"""
        sdf_content = f'''<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <pose>{x} {y} {z} 0 0 0</pose>
    <static>false</static>
    <link name="ball_link">
      <visual name="ball_visual">
        <geometry>
          <sphere>
            <radius>{radius}</radius>
          </sphere>
        </geometry>
        <material>
          <script>
            <name>Gazebo/Red</name>
          </script>
        </material>
      </visual>
      <collision name="ball_collision">
        <geometry>
          <sphere>
            <radius>{radius}</radius>
          </sphere>
        </geometry>
      </collision>
      <inertial>
        <mass>0.1</mass>
        <inertia>
          <ixx>0.004</ixx>
          <iyy>0.004</iyy>
          <izz>0.004</izz>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyz>0</iyz>
        </inertia>
      </inertial>
    </link>
  </model>
</sdf>'''
        return sdf_content
    
    def spawn_ball(self, name, x, y, z):
        """Spawn a single red ball"""
        request = SpawnEntity.Request()
        request.name = name
        request.xml = self.create_red_ball_sdf(name, x, y, z)
        request.robot_namespace = ""
        request.initial_pose.position.x = float(x)
        request.initial_pose.position.y = float(y) 
        request.initial_pose.position.z = float(z)
        request.reference_frame = "world"
        
        future = self.spawn_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        
        if future.result() is not None:
            if future.result().success:
                self.get_logger().info(f'Successfully spawned {name} at ({x}, {y}, {z})')
            else:
                self.get_logger().error(f'Failed to spawn {name}: {future.result().status_message}')
        else:
            self.get_logger().error(f'Service call failed for {name}')
    
    def spawn_red_balls(self):
        """Spawn multiple red balls in the environment"""
        balls = [
            ("red_ball_1", 2.0, 1.0, 0.15),   # Increased height to match radius
            ("red_ball_2", -1.5, -1.5, 0.15), # Increased height to match radius
            ("red_ball_3", 0.5, -2.0, 0.15)   # Increased height to match radius
        ]
        
        self.get_logger().info("Starting to spawn red balls...")
        
        for name, x, y, z in balls:
            self.spawn_ball(name, x, y, z)
            time.sleep(1.0)  # Wait between spawns
        
        self.get_logger().info("Finished spawning all red balls!")

def main(args=None):
    rclpy.init(args=args)
    
    try:
        spawner = RedBallSpawner()
        # Keep node alive briefly to complete spawning
        time.sleep(2.0)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Error: {e}")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()
