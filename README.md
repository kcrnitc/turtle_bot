# TurtleBot3 Ball Search with LiDAR

A ROS 2 package for TurtleBot3 that searches and navigates to red balls using LiDAR detection in a Gazebo simulation environment.

## Features

- **LiDAR and Camera based Ball Detection**: Uses laser camera to detect and laser scan to locate red balls
- **Autonomous Navigation**: Robot autonomously rotates to search and moves toward detected balls
- **Front-mounted Camera**: TurtleBot3 equipped with front-facing camera for visual feedback
- **Gazebo Integration**: Complete simulation setup with empty world environment


## Prerequisites

- ROS 2 Humble
- Gazebo 11
- TurtleBot3 packages

## Installation

```bash
cd ~/turtle_ws/src
git clone https://github.com/kcrnitc/turtle_bot.git turtle_search
cd ~/turtle_ws
colcon build --packages-select turtle_search
source install/setup.bash
```

## Usage

### Launch the Ball Search Simulation

```bash
ros2 launch turtle_search lidar_red_ball_search.launch.py
```

This will:
1. Start Gazebo with an empty world
2. Spawn TurtleBot3 with front camera
3. Start the LiDAR ball detector
4. Spawn red balls automatically
5. Begin autonomous ball searching

### Robot Behavior

- **Search Mode**: Robot rotates in place scanning for balls with LiDAR and Camera
- **Approach Mode**: When ball detected, robot moves toward it
- **Stop Condition**: Robot stops when within 0.5m of the ball

## Topics

- `/scan`: LiDAR data from the robot
- `/camera/image_raw`: Camera feed from front-mounted camera  
- `/camera/camera_info`: Camera calibration information
- `/cmd_vel`: Velocity commands to control the robot
- `/odom`: Robot odometry data

## Package Structure

```
turtle_search/
├── launch/
│   └── lidar_red_ball_search.launch.py  # Main launch file
├── scripts/
│   ├── lidar_red_ball_detector.py       # Main ball detection node
│   └── spawn_red_balls_service.py       # Ball spawning service
├── urdf/
│   └── simple_burger_clean.urdf         # TurtleBot3 with front camera
├── CMakeLists.txt
├── package.xml
└── README.md
```

## Key Components

### LiDAR Ball Detector (`lidar_red_ball_detector.py`)
- Processes laser scan data to detect cylindrical objects (balls)
- Implements search and approach behaviors
- Controls robot movement via velocity commands

### Ball Spawner (`spawn_red_balls_service.py`)  
- Automatically spawns red balls in random locations
- Ensures balls are placed away from the robot
- Provides continuous targets for the search algorithm

### Robot Model (`simple_burger_clean.urdf`)
- TurtleBot3 Burger with front-mounted camera
- Complete sensor suite including LiDAR and camera
- Self-contained URDF with all necessary materials and plugins

## Repository

**GitHub Repository:** https://github.com/kcrnitc/turtle_bot

## Troubleshooting

- Ensure all TurtleBot3 dependencies are installed
- Check that Gazebo launches properly
- Verify camera and LiDAR topics are publishing data

## Contributing

Feel free to submit issues and pull requests on the GitHub repository.

## License

This project is open source. Please check the repository for license details.


