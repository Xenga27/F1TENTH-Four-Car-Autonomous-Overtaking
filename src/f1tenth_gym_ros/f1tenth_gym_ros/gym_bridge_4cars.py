# MIT License
# 4-agent ROS 2 bridge for F1TENTH Gym.
# Keeps the original gym_bridge.py untouched.

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist, TransformStamped
from ackermann_msgs.msg import AckermannDriveStamped
from tf2_ros import TransformBroadcaster

import gym
import numpy as np
from transforms3d import euler


class GymBridge(Node):
    def __init__(self):
        super().__init__('gym_bridge')

        # Existing ego and opponent parameters.
        defaults = {
            'ego_namespace': 'ego_racecar',
            'ego_odom_topic': 'odom',
            'ego_scan_topic': 'scan',
            'ego_drive_topic': 'drive',
            'opp_namespace': 'opp_racecar',
            'opp_odom_topic': 'odom',
            'opp_scan_topic': 'opp_scan',
            'opp_drive_topic': 'opp_drive',
            'opp2_namespace': 'opp2_racecar',
            'opp2_odom_topic': 'odom',
            'opp2_scan_topic': 'opp2_scan',
            'opp2_drive_topic': 'opp2_drive',
            'opp3_namespace': 'opp3_racecar',
            'opp3_odom_topic': 'odom',
            'opp3_scan_topic': 'opp3_scan',
            'opp3_drive_topic': 'opp3_drive',
            'scan_distance_to_base_link': 0.0,
            'scan_fov': 4.7,
            'scan_beams': 1080,
            'map_path': '',
            'map_img_ext': '.png',
            'num_agent': 4,
            'sx': 0.0, 'sy': 0.0, 'stheta': 0.0,
            'sx1': 0.0, 'sy1': 0.0, 'stheta1': 0.0,
            'sx2': 0.0, 'sy2': 0.0, 'stheta2': 0.0,
            'sx3': 0.0, 'sy3': 0.0, 'stheta3': 0.0,
            'kb_teleop': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.num_agents = int(self.get_parameter('num_agent').value)
        if not 1 <= self.num_agents <= 4:
            raise ValueError('num_agent must be between 1 and 4.')

        scan_fov = float(self.get_parameter('scan_fov').value)
        scan_beams = int(self.get_parameter('scan_beams').value)
        if scan_beams < 2:
            raise ValueError('scan_beams must be at least 2.')
        self.angle_min = -scan_fov / 2.0
        self.angle_max = scan_fov / 2.0
        self.angle_inc = scan_fov / float(scan_beams - 1)
        self.scan_distance = float(
            self.get_parameter('scan_distance_to_base_link').value)

        # Per-car namespace/topic/initial-pose configuration.
        specs = [
            ('ego', 'ego_namespace', 'ego_scan_topic', 'ego_odom_topic',
             'ego_drive_topic', 'sx', 'sy', 'stheta'),
            ('opp', 'opp_namespace', 'opp_scan_topic', 'opp_odom_topic',
             'opp_drive_topic', 'sx1', 'sy1', 'stheta1'),
            ('opp2', 'opp2_namespace', 'opp2_scan_topic', 'opp2_odom_topic',
             'opp2_drive_topic', 'sx2', 'sy2', 'stheta2'),
            ('opp3', 'opp3_namespace', 'opp3_scan_topic', 'opp3_odom_topic',
             'opp3_drive_topic', 'sx3', 'sy3', 'stheta3'),
        ]

        self.cars = []
        for label, ns_p, scan_p, odom_p, drive_p, x_p, y_p, yaw_p in specs[:self.num_agents]:
            namespace = str(self.get_parameter(ns_p).value).strip('/')
            scan_topic = str(self.get_parameter(scan_p).value)
            odom_name = str(self.get_parameter(odom_p).value).strip('/')
            drive_topic = str(self.get_parameter(drive_p).value)
            pose = [
                float(self.get_parameter(x_p).value),
                float(self.get_parameter(y_p).value),
                float(self.get_parameter(yaw_p).value),
            ]
            self.cars.append({
                'label': label,
                'namespace': namespace,
                'scan_topic': scan_topic,
                'odom_topic': f'/{namespace}/{odom_name}',
                'drive_topic': drive_topic,
                'pose': pose,
                'speed': [0.0, 0.0, 0.0],
                'steer': 0.0,
                'requested_speed': 0.0,
                'scan': [],
                'drive_received': False,
            })

        self.env = gym.make(
            'f110_gym:f110-v0',
            map=self.get_parameter('map_path').value,
            map_ext=self.get_parameter('map_img_ext').value,
            num_agents=self.num_agents,
        )
        initial_poses = np.asarray([car['pose'] for car in self.cars], dtype=float)
        self.obs, _, self.done, _ = self.env.reset(initial_poses)
        self._update_sim_state()

        self.br = TransformBroadcaster(self)

        # Publishers and independent drive subscribers for every car.
        for index, car in enumerate(self.cars):
            car['scan_pub'] = self.create_publisher(
                LaserScan, car['scan_topic'], 10)
            car['odom_pub'] = self.create_publisher(
                Odometry, car['odom_topic'], 10)
            car['drive_sub'] = self.create_subscription(
                AckermannDriveStamped,
                car['drive_topic'],
                lambda msg, i=index: self._drive_callback(i, msg),
                10,
            )

        self.reset_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose',
            self.ego_reset_callback, 10)

        # Retain the original opponent reset interface for car 2.
        if self.num_agents >= 2:
            self.opp_reset_sub = self.create_subscription(
                PoseStamped, '/goal_pose', self.opp_reset_callback, 10)

        if self.get_parameter('kb_teleop').value:
            self.teleop_sub = self.create_subscription(
                Twist, '/cmd_vel', self.teleop_callback, 10)

        self.drive_timer = self.create_timer(0.01, self.drive_timer_callback)
        self.publish_timer = self.create_timer(0.004, self.timer_callback)

        self.get_logger().info(
            f'4-car Gym bridge ready: {self.num_agents} agent(s). '
            f'Drive topics: {[c["drive_topic"] for c in self.cars]}')

    def _drive_callback(self, index, msg):
        car = self.cars[index]
        car['requested_speed'] = float(msg.drive.speed)
        car['steer'] = float(msg.drive.steering_angle)
        car['drive_received'] = True

    def teleop_callback(self, twist_msg):
        car = self.cars[0]
        car['requested_speed'] = float(twist_msg.linear.x)
        car['steer'] = 0.3 if twist_msg.angular.z > 0.0 else (
            -0.3 if twist_msg.angular.z < 0.0 else 0.0)
        car['drive_received'] = True

    def drive_timer_callback(self):
        # Cars without a controller command remain stopped. The simulation
        # still advances so that all LiDAR topics can come online.
        actions = np.asarray([
            [car['steer'], car['requested_speed']] for car in self.cars
        ], dtype=float)
        self.obs, _, self.done, _ = self.env.step(actions)
        self._update_sim_state()

    def _update_sim_state(self):
        for i, car in enumerate(self.cars):
            car['pose'] = [
                float(self.obs['poses_x'][i]),
                float(self.obs['poses_y'][i]),
                float(self.obs['poses_theta'][i]),
            ]
            car['speed'] = [
                float(self.obs['linear_vels_x'][i]),
                float(self.obs['linear_vels_y'][i]),
                float(self.obs['ang_vels_z'][i]),
            ]
            car['scan'] = list(self.obs['scans'][i])

    def timer_callback(self):
        stamp = self.get_clock().now().to_msg()
        for car in self.cars:
            scan = LaserScan()
            scan.header.stamp = stamp
            scan.header.frame_id = f'{car["namespace"]}/laser'
            scan.angle_min = self.angle_min
            scan.angle_max = self.angle_max
            scan.angle_increment = self.angle_inc
            scan.range_min = 0.0
            scan.range_max = 30.0
            scan.ranges = car['scan']
            car['scan_pub'].publish(scan)

            self._publish_odom(car, stamp)
            self._publish_base_transform(car, stamp)
            self._publish_laser_transform(car, stamp)
            self._publish_wheel_transforms(car, stamp)

    def _publish_odom(self, car, stamp):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.child_frame_id = f'{car["namespace"]}/base_link'
        x, y, yaw = car['pose']
        q = euler.euler2quat(0.0, 0.0, yaw, axes='sxyz')
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.x = q[1]
        msg.pose.pose.orientation.y = q[2]
        msg.pose.pose.orientation.z = q[3]
        msg.pose.pose.orientation.w = q[0]
        msg.twist.twist.linear.x = car['speed'][0]
        msg.twist.twist.linear.y = car['speed'][1]
        msg.twist.twist.angular.z = car['speed'][2]
        car['odom_pub'].publish(msg)

    def _publish_base_transform(self, car, stamp):
        x, y, yaw = car['pose']
        q = euler.euler2quat(0.0, 0.0, yaw, axes='sxyz')
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'map'
        tf.child_frame_id = f'{car["namespace"]}/base_link'
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = 0.0
        tf.transform.rotation.x = q[1]
        tf.transform.rotation.y = q[2]
        tf.transform.rotation.z = q[3]
        tf.transform.rotation.w = q[0]
        self.br.sendTransform(tf)

    def _publish_laser_transform(self, car, stamp):
        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = f'{car["namespace"]}/base_link'
        tf.child_frame_id = f'{car["namespace"]}/laser'
        tf.transform.translation.x = self.scan_distance
        tf.transform.rotation.w = 1.0
        self.br.sendTransform(tf)

    def _publish_wheel_transforms(self, car, stamp):
        q = euler.euler2quat(0.0, 0.0, car['steer'], axes='sxyz')
        for side in ('left', 'right'):
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = f'{car["namespace"]}/front_{side}_hinge'
            tf.child_frame_id = f'{car["namespace"]}/front_{side}_wheel'
            tf.transform.rotation.x = q[1]
            tf.transform.rotation.y = q[2]
            tf.transform.rotation.z = q[3]
            tf.transform.rotation.w = q[0]
            self.br.sendTransform(tf)

    def _reset_env(self, changed_index=None, new_pose=None):
        poses = [list(car['pose']) for car in self.cars]
        if changed_index is not None:
            poses[changed_index] = list(new_pose)
        self.obs, _, self.done, _ = self.env.reset(np.asarray(poses, dtype=float))
        self._update_sim_state()

    def ego_reset_callback(self, pose_msg):
        p = pose_msg.pose.pose.position
        q = pose_msg.pose.pose.orientation
        _, _, yaw = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        self._reset_env(0, [p.x, p.y, yaw])

    def opp_reset_callback(self, pose_msg):
        p = pose_msg.pose.position
        q = pose_msg.pose.orientation
        _, _, yaw = euler.quat2euler([q.w, q.x, q.y, q.z], axes='sxyz')
        self._reset_env(1, [p.x, p.y, yaw])

    def destroy_node(self):
        try:
            self.env.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GymBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
