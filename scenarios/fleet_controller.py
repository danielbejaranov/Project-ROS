"""Four independent LiDAR policies; odometry only measures laps and final stop."""
import argparse
import csv
import json
from pathlib import Path
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool, String, Float64

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from daniel_gap.core import LapCounter
from daniel_gap.fast_core import FastGapController
from daniel_gap.obstacle_core import MidpointGapController
from scenarios.fleet_common import load_config, topics, CONTROL_KEYS


class FleetController(Node):
    def __init__(self, config, environment, out):
        super().__init__('fleet_controllers')
        self.target, self.failed, self.stop_all = config['target_laps'], False, False
        self.cars = {}; p = config['profiles'][environment]
        policy = FastGapController if p['controller'] == 'fast' else MidpointGapController
        out.mkdir(parents=True, exist_ok=True)
        for c in config['vehicles']:
            name = c['name']; t = topics(name)
            f = (out/f'laps_{name}.csv').open('w', newline='')
            writer = csv.writer(f); writer.writerow(['lap', 'seconds']); f.flush()
            self.cars[name] = {'counter': LapCounter(*c['start']),
                'policy': policy(**{k:p[k] for k in CONTROL_KEYS}),
                'drive': self.create_publisher(AckermannDriveStamped, t['drive'], 10),
                'status': self.create_publisher(String, t['status'], 10),
                'origin_pub': self.create_publisher(Float64, t['timing_origin'],
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
                'origin': None, 'stamp': None, 'last_scan_wall': None,
                'command': (0., 0.), 'collision': False, 'file': f, 'csv': writer}
            self.create_subscription(LaserScan, t['scan'], lambda m,n=name:self.scan(n,m), qos_profile_sensor_data)
            self.create_subscription(Odometry, t['odom'], lambda m,n=name:self.odom(n,m), qos_profile_sensor_data)
            self.create_subscription(Bool, t['collision'], lambda m,n=name:self.collision(n,m), 10)
        self.create_timer(.1, self.watchdog)

    def send(self, name):
        c = self.cars[name]; m = AckermannDriveStamped()
        if c['stamp'] is not None:
            m.header.stamp.sec, m.header.stamp.nanosec = c['stamp']
        m.drive.steering_angle, m.drive.speed = c['command']; self.cars[name]['drive'].publish(m)

    def scan(self, name, msg):
        c = self.cars[name]; stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        c['last_scan_wall'] = time.monotonic()
        if stamp != c['stamp']:
            c['stamp'] = stamp
            steer, speed = c['policy'].command(msg.ranges, msg.angle_min, msg.angle_increment)
            c['command'] = (float(steer), 0. if self.stop_all or self.failed else float(speed))
        self.send(name)

    def collision(self, name, msg):
        if msg.data:
            self.cars[name]['collision'] = True; self.failed = True
            self.cars[name]['counter'].invalid = True; self.stop()

    def stop(self):
        for name,c in self.cars.items():
            c['command'] = (c['command'][0], 0.); self.send(name)

    def odom(self, name, msg):
        c = self.cars[name]; p = msg.pose.pose.position
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if c['origin'] is None:
            c['origin'] = stamp; c['origin_pub'].publish(Float64(data=stamp))
        duration = c['counter'].update(p.x, p.y, stamp)
        if duration is not None:
            c['csv'].writerow([len(c['counter'].times), duration]); c['file'].flush()
            print(f'{name.upper()} LAP {len(c["counter"].times)}/{self.target} {duration:.3f}s', flush=True)
        self.failed |= c['counter'].invalid
        self.stop_all = all(len(v['counter'].times) >= self.target for v in self.cars.values())
        if self.stop_all or self.failed: self.stop()
        state = {'vehicle':name, 'laps':c['counter'].times, 'target_laps':self.target,
            'finished':len(c['counter'].times)>=self.target, 'global_stop':self.stop_all,
            'invalid':c['counter'].invalid, 'collision':c['collision'], 'origin':c['origin'],
            'current_lap_seconds':stamp-c['counter'].started,
            'sim_time':stamp, 'x':p.x, 'y':p.y, 'measured_vx':msg.twist.twist.linear.x}
        c['status'].publish(String(data=json.dumps(state)))

    def watchdog(self):
        for name,c in self.cars.items():
            if c['last_scan_wall'] is None or time.monotonic()-c['last_scan_wall'] > .5:
                c['command'] = (c['command'][0], 0.); self.send(name)

    def close(self):
        if rclpy.ok(): self.stop()
        for c in self.cars.values(): c['file'].close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True); p.add_argument('--out', type=Path, required=True)
    p.add_argument('--environment', choices=('free','obstacles'), required=True)
    a, ros = p.parse_known_args(); rclpy.init(args=ros)
    node=FleetController(load_config(a.config), a.environment, a.out)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
