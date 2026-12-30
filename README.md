# Autonomous Mobile Manipulator (UR5e + Differential-Drive Base + RGB-D Perception)

![Mobile UR5e Autonomous Pick and Deliver Demo](assets/demo.gif)

An end-to-end mobile manipulation stack in **ROS 2 Lyrical** and **Gazebo (`gz sim`)**, uniting a 6-DOF **Universal Robots UR5e** arm with a 4-wheel differential-drive mobile base, front 2D LiDAR (`/scan`), and a mast-mounted RGB-D camera (`/camera/image` & `/camera/depth_image`).

## System Architecture
1. **Unified Mobile Manipulator URDF (`mobile_ur5e.urdf.xacro`):** Combines a differential-drive chassis (`gz-sim-diff-drive-system`), caster wheels, 2D LiDAR, tilted RGB-D camera mast, and a front-mounted UR5e manipulator (`gz_ros2_control`).
2. **Dual Control Architecture (`ros2_controllers.yaml`):** Simultaneously manages base velocity control (`/cmd_vel` + `/odom`) and 6-DOF arm trajectory execution (`/arm_controller/follow_joint_trajectory`).
3. **Autonomous Pick-and-Deliver Executive (`mobile_pick_deliver.py`):**
   * Navigates from home `(0.0, 0.0)` to the pickup station `(1.78, 0.0)` using closed-loop `/odom` proportional control.
   * Performs onboard HSV segmentation + depth lookup on the mast RGB-D camera feed to verify target object depth.
   * Executes a multi-stage arm trajectory to reach, grasp, and transport the cube across the warehouse to the blue drop-off station `(0.0, 2.40)`, logging mission telemetry to `results/mobile_manip_benchmark.csv`.

## Quick Start
```bash
# 1. Build workspace
cd ~/mobile_manip_ws
colcon build --packages-select mobile_manipulator_bot --symlink-install
source install/setup.bash

# 2. Launch unified mobile UR5e robot in warehouse world
ros2 launch mobile_manipulator_bot mobile_robot_bringup.launch.py

# 3. Run autonomous pick-and-deliver executive (Terminal 2)
ros2 run mobile_manipulator_bot mobile_pick_deliver.py
```
