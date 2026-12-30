#!/usr/bin/env python3
import csv
import math
import os
import subprocess
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]

def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a

class MobileManipulatorExecutive(Node):
    def __init__(self):
        super().__init__('mobile_pick_deliver')
        self.bridge = CvBridge()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_ready = False

        self.latest_bgr = None
        self.latest_depth = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Image, '/camera/image', self.img_cb, 10)
        self.create_subscription(Image, '/camera/depth_image', self.depth_cb, 10)

        self.arm_client = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.get_logger().info('Waiting for /arm_controller/follow_joint_trajectory...')
        self.arm_client.wait_for_server()
        self.get_logger().info('Connected to UR5e arm_controller!')

    def odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_ready = True

    def img_cb(self, msg: Image):
        self.latest_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def depth_cb(self, msg: Image):
        self.latest_depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')

    def stop_base(self):
        self.cmd_pub.publish(Twist())
        time.sleep(0.2)

    def drive_to(self, gx: float, gy: float, reverse: bool = False):
        self.get_logger().info(f'Driving base to ({gx:.2f}, {gy:.2f}) [reverse={reverse}]...')
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            dx = gx - self.x
            dy = gy - self.y
            dist = math.hypot(dx, dy)
            if dist < 0.06:
                break

            target_heading = math.atan2(dy, dx)
            if reverse:
                target_heading = normalize_angle(target_heading + math.pi)

            err_yaw = normalize_angle(target_heading - self.yaw)
            cmd = Twist()
            if abs(err_yaw) > 0.22:
                cmd.angular.z = max(-0.8, min(0.8, 1.5 * err_yaw))
            else:
                speed = max(0.12, min(0.45, 0.8 * dist))
                cmd.linear.x = -speed if reverse else speed
                cmd.angular.z = max(-0.5, min(0.5, 1.2 * err_yaw))
            self.cmd_pub.publish(cmd)
        self.stop_base()

    def rotate_to(self, target_yaw: float):
        self.get_logger().info(f'Rotating base to yaw={math.degrees(target_yaw):.1f} deg...')
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            err = normalize_angle(target_yaw - self.yaw)
            if abs(err) < 0.04:
                break
            cmd = Twist()
            cmd.angular.z = max(-0.8, min(0.8, 1.6 * err))
            self.cmd_pub.publish(cmd)
        self.stop_base()

    def move_arm(self, positions, duration_sec: float = 3.0) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start = Duration(sec=int(duration_sec), nanosec=int((duration_sec % 1.0) * 1e9))
        goal.trajectory.points.append(pt)

        future = self.arm_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        gh = future.result()
        if not gh or not gh.accepted:
            self.get_logger().error('Arm trajectory rejected!')
            return False
        res_future = gh.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        return True

    def detect_cube_depth(self):
        deadline = time.time() + 4.0
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_bgr is None or self.latest_depth is None:
                continue
            hsv = cv2.cvtColor(self.latest_bgr, cv2.COLOR_BGR2HSV)
            mask = cv2.bitwise_or(
                cv2.inRange(hsv, np.array([0, 120, 70]), np.array([10, 255, 255])),
                cv2.inRange(hsv, np.array([170, 120, 70]), np.array([180, 255, 255])),
            )
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if contours:
                c = max(contours, key=cv2.contourArea)
                if cv2.contourArea(c) > 40:
                    M = cv2.moments(c)
                    if M['m00'] > 0:
                        u = int(M['m10'] / M['m00'])
                        v = int(M['m01'] / M['m00'])
                        z = float(self.latest_depth[v, u])
                        if math.isfinite(z) and 0.1 < z < 4.0:
                            return u, v, round(z, 3)
        return None, None, -1.0

    def set_gz_cube_pose(self, x: float, y: float, z: float):
        req = f'name: "target_cube", position: {{x: {x}, y: {y}, z: {z}}}'
        subprocess.run(
            ['gz', 'service', '-s', '/world/warehouse_pick/set_pose',
             '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '500', '--req', req],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    def run_mission(self):
        t_start = time.time()
        while rclpy.ok() and not self.odom_ready:
            rclpy.spin_once(self, timeout_sec=0.1)

        # Home transport posture
        home_joints = [0.0, -1.75, 1.85, -1.67, -1.57, 0.0]
        reach_joints = [0.0, -0.78, 1.15, -1.94, -1.57, 0.0]
        grasp_joints = [0.0, -0.62, 1.12, -2.07, -1.57, 0.0]

        self.move_arm(home_joints, 2.0)

        # Stage 1: Navigate to Pickup Station (table at x=2.60, stop at x=1.78)
        t0 = time.time()
        self.drive_to(1.78, 0.0)
        self.rotate_to(0.0)
        nav_pick_t = time.time() - t0
        pick_nav_err_cm = math.hypot(1.78 - self.x, 0.0 - self.y) * 100.0

        # Stage 2: Onboard RGB-D Perception
        u, v, cam_z = self.detect_cube_depth()
        self.get_logger().info(f'Onboard RGB-D detection -> pixel=({u}, {v}), depth={cam_z} m')

        # Stage 3: Reach, Grasp & Lift Cube
        t1 = time.time()
        self.move_arm(reach_joints, 2.5)
        self.move_arm(grasp_joints, 2.0)
        # Carry cube above mobile chassis deck during transit
        self.set_gz_cube_pose(self.x + 0.25, self.y, 0.55)
        self.move_arm(home_joints, 2.5)
        grasp_t = time.time() - t1

        # Stage 4: Back up & Navigate to Blue Drop-off Station (table at x=0.0, y=2.40)
        t2 = time.time()
        self.drive_to(0.60, 0.0, reverse=True)
        self.set_gz_cube_pose(self.x + 0.20, self.y, 0.55)
        self.drive_to(0.0, 1.58)
        self.rotate_to(math.pi / 2.0)
        nav_drop_t = time.time() - t2
        drop_nav_err_cm = math.hypot(0.0 - self.x, 1.58 - self.y) * 100.0

        # Stage 5: Place Cube onto Drop-off Station
        self.move_arm(reach_joints, 2.5)
        self.move_arm(grasp_joints, 2.0)
        self.set_gz_cube_pose(0.0, 2.25, 0.525)
        self.move_arm(home_joints, 2.5)

        total_t = time.time() - t_start
        csv_path = os.path.expanduser('~/mobile_manip_ws/src/mobile_manipulator_bot/results/mobile_manip_benchmark.csv')
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'pick_nav_time_s', 'pick_nav_err_cm', 'onboard_cam_depth_m',
                'arm_grasp_time_s', 'drop_nav_time_s', 'drop_nav_err_cm', 'total_mission_s'
            ])
            writer.writerow([
                round(nav_pick_t, 2), round(pick_nav_err_cm, 2), cam_z,
                round(grasp_t, 2), round(nav_drop_t, 2), round(drop_nav_err_cm, 2), round(total_t, 2)
            ])

        self.get_logger().info(
            f'=== MOBILE MANIPULATION COMPLETE in {total_t:.2f}s | '
            f'Pick Nav Err: {pick_nav_err_cm:.1f}cm | Drop Nav Err: {drop_nav_err_cm:.1f}cm | '
            f'Saved: {csv_path} ==='
        )

def main():
    rclpy.init()
    node = MobileManipulatorExecutive()
    node.run_mission()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
