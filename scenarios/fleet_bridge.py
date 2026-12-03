"""Native ROS 2 bridge for four agents in one unchanged F1TENTH Gym instance."""
import argparse
import math
from pathlib import Path
import sys
import time
import gym
import numpy as np
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scenarios.fleet_common import load_config, topics, physics_action, fresh_command


class FleetBridge(Node):
    def __init__(self, config, map_path, mode):
        super().__init__('fleet_bridge')
        self.names = [c['name'] for c in config['vehicles']]
        self.mode, self.steps, self.last_publish = mode, 0, 0.
        self.commands = {n: (0., 0.) for n in self.names}
        self.ready = set()
        # No timestep, integrator or vehicle parameter overrides.
        self.env = gym.make('f110_gym:f110-v0', map=str(map_path), map_ext='.png', num_agents=4)
        self.obs, _, _, _ = self.env.reset(np.array([c['start'] for c in config['vehicles']]))
        self.clock = self.create_publisher(Clock, '/clock', 10)
        self.br = TransformBroadcaster(self)
        self.car_publishers = {}
        for name in self.names:
            t = topics(name)
            self.car_publishers[name] = {
                'scan': self.create_publisher(LaserScan, t['scan'], 10),
                'odom': self.create_publisher(Odometry, t['odom'], 10),
                'collision': self.create_publisher(Bool, t['collision'], 10)}
            self.create_subscription(AckermannDriveStamped, t['drive'],
                                     lambda msg, n=name: self.command(n, msg), 10)
        self.create_timer(.001 if mode == 'lockstep' else .01, self.step)
        print('FLEET_BRIDGE agents=4 timestep=0.01 physics_overrides={} mode='+mode, flush=True)

    def command(self, name, msg):
        speed, steer = float(msg.drive.speed), float(msg.drive.steering_angle)
        if not (math.isfinite(speed) and math.isfinite(steer) and
                0 <= speed <= 20.00001 and abs(steer) <= .418901):
            raise ValueError(f'Unsafe command for {name}')
        # A command carries the source scan timestamp. Late commands cannot
        # satisfy the barrier for a later physics step in lockstep mode.
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if not fresh_command(stamp, self.steps, self.mode):
            return
        self.commands[name] = (steer, speed)
        self.ready.add(name)

    def step(self):
        if self.mode == 'lockstep' and len(self.ready) != len(self.names):
            if time.monotonic()-self.last_publish > .1:
                self.publish_state()
            return
        if len(self.ready) == len(self.names):
            self.obs, _, _, _ = self.env.step(np.asarray(physics_action(self.commands, self.names)))
            self.steps += 1
            if self.mode == 'lockstep':
                self.ready.clear()
        self.publish_state()

    def publish_state(self):
        self.last_publish = time.monotonic()
        ns = self.steps*10_000_000
        stamp = Time(sec=ns//10**9, nanosec=ns % 10**9)
        self.clock.publish(Clock(clock=stamp))
        for i, name in enumerate(self.names):
            pub = self.car_publishers[name]
            scan = LaserScan()
            scan.header.stamp = stamp; scan.header.frame_id = name+'/laser'
            scan.angle_min = -2.35; scan.angle_max = 2.35
            scan.angle_increment = 4.7/1079; scan.range_min = 0.; scan.range_max = 30.
            scan.ranges = list(self.obs['scans'][i]); pub['scan'].publish(scan)
            x, y, yaw = [float(self.obs[k][i]) for k in ('poses_x', 'poses_y', 'poses_theta')]
            odom = Odometry(); odom.header.stamp = stamp
            odom.header.frame_id = 'map'; odom.child_frame_id = name+'/base_link'
            odom.pose.pose.position.x = x; odom.pose.pose.position.y = y
            odom.pose.pose.orientation.z = math.sin(yaw/2); odom.pose.pose.orientation.w = math.cos(yaw/2)
            odom.twist.twist.linear.x = float(self.obs['linear_vels_x'][i])
            odom.twist.twist.linear.y = float(self.obs['linear_vels_y'][i])
            odom.twist.twist.angular.z = float(self.obs['ang_vels_z'][i])
            pub['odom'].publish(odom)
            pub['collision'].publish(Bool(data=bool(self.obs['collisions'][i])))
            tf = TransformStamped(); tf.header = odom.header; tf.child_frame_id = name+'/base_link'
            tf.transform.translation.x = x; tf.transform.translation.y = y
            tf.transform.rotation = odom.pose.pose.orientation
            transforms = [tf]
            laser = TransformStamped(); laser.header.stamp = stamp
            laser.header.frame_id = name+'/base_link'; laser.child_frame_id = name+'/laser'
            laser.transform.rotation.w = 1.; transforms.append(laser)
            for side in ('left', 'right'):
                wheel = TransformStamped(); wheel.header.stamp = stamp
                wheel.header.frame_id = name+f'/front_{side}_hinge'
                wheel.child_frame_id = name+f'/front_{side}_wheel'
                steer = self.commands[name][0]
                wheel.transform.rotation.z = math.sin(steer/2); wheel.transform.rotation.w = math.cos(steer/2)
                transforms.append(wheel)
            self.br.sendTransform(transforms)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True); p.add_argument('--map-stem', type=Path, required=True)
    p.add_argument('--mode', choices=('lockstep', 'wall'), default='lockstep')
    a, ros = p.parse_known_args(); rclpy.init(args=ros)
    node = FleetBridge(load_config(a.config), a.map_stem, a.mode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.env.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
