"""Receive and record all four cars; publish measured paths and live RViz HUD."""
import argparse
import csv
import json
from pathlib import Path
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.serialization import serialize_message
import rosbag2_py
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool, String, Float64
from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scenarios.fleet_common import load_config, topics, all_finished
from ros2_validation.recording_policy import (TELEMETRY_COLUMNS, positive_stride,
    selected_scan, bag_timestamp_ns, stamp_ns, telemetry_row, recording_metadata)


class FleetMonitor(Node):
    def __init__(self, config, environment, out, timeout, scan_stride):
        super().__init__('fleet_monitor')
        self.config, self.environment, self.out = config, environment, out
        self.names = [c['name'] for c in config['vehicles']]
        self.t = {n:topics(n) for n in self.names}
        self.target, self.stride = config['target_laps'], scan_stride
        self.timeout, self.started_wall = timeout, time.monotonic()
        self.clock_ns, self.sim, self.last_console = 0, 0., -10.
        self.finished, self.reason, self.stopped_since = False, None, None
        self.states = dict.fromkeys(self.names); self.odom = dict.fromkeys(self.names)
        self.origins = dict.fromkeys(self.names)
        self.collisions = dict.fromkeys(self.names, False)
        self.commands = dict.fromkeys(self.names, 0.)
        self.scan_topics = frozenset(t['scan'] for t in self.t.values())
        self.header_topics = self.scan_topics | frozenset(t['odom'] for t in self.t.values())
        self.counts, self.stored, self.paths, self.files, self.csv, self.path_pub = {}, {}, {}, {}, {}, {}
        self.markers = self.create_publisher(MarkerArray, '/fleet/markers', 10)
        out.mkdir(parents=True, exist_ok=True)
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(rosbag2_py.StorageOptions(uri=str(out/'rosbag'), storage_id='sqlite3'),
                         rosbag2_py.ConverterOptions('', ''))
        specs = [('/clock', Clock, 'rosgraph_msgs/msg/Clock', 10)]
        self.lookup = {}
        for name,t in self.t.items():
            self.files[name] = (out/f'telemetry_{name}.csv').open('w', newline='')
            self.csv[name] = csv.writer(self.files[name]); self.csv[name].writerow(TELEMETRY_COLUMNS)
            self.paths[name] = PathMsg(); self.paths[name].header.frame_id = 'map'
            self.path_pub[name] = self.create_publisher(PathMsg, f'/{name}/path', 5)
            for key, cls, typename, qos in [
                ('scan',LaserScan,'sensor_msgs/msg/LaserScan',qos_profile_sensor_data),
                ('odom',Odometry,'nav_msgs/msg/Odometry',qos_profile_sensor_data),
                ('drive',AckermannDriveStamped,'ackermann_msgs/msg/AckermannDriveStamped',10),
                ('collision',Bool,'std_msgs/msg/Bool',10),
                ('status',String,'std_msgs/msg/String',10),
                ('timing_origin',Float64,'std_msgs/msg/Float64',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))]:
                specs.append((t[key],cls,typename,qos)); self.lookup[t[key]] = (name,key)
        for topic,cls,typename,qos in specs:
            self.counts[topic] = self.stored[topic] = 0
            self.writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=typename,serialization_format='cdr'))
            self.create_subscription(cls,topic,lambda m,t=topic:self.receive(t,m),qos)
        self.create_timer(.2,self.display)
        print(f'RECORDING four_agents environment={environment} scan_stride={scan_stride} measured_vx/vy[m/s] x/y[m]',flush=True)

    def receive(self, topic, msg):
        self.counts[topic] += 1
        if topic == '/clock': self.clock_ns = stamp_ns(msg.clock); self.sim = self.clock_ns/1e9
        if topic not in self.scan_topics or selected_scan(self.counts[topic],self.stride):
            self.writer.write(topic,serialize_message(msg),bag_timestamp_ns(topic,msg,self.clock_ns,self.header_topics))
            self.stored[topic] += 1
        if topic in self.lookup:
            name,kind = self.lookup[topic]
            if kind == 'collision': self.collisions[name] |= bool(msg.data)
            elif kind == 'drive': self.commands[name] = float(msg.drive.speed)
            elif kind == 'timing_origin': self.origins[name] = float(msg.data)
            elif kind == 'status': self.states[name] = json.loads(msg.data)
            elif kind == 'odom':
                self.odom[name] = msg
                if self.counts[topic] % 10 == 1:
                    laps = len(self.states[name]['laps']) if self.states[name] else 0
                    self.csv[name].writerow(telemetry_row(msg,self.commands[name],laps))
                if self.counts[topic] % 50 == 1:
                    pose=PoseStamped();pose.header=msg.header;pose.pose=msg.pose.pose
                    self.paths[name].header=msg.header;self.paths[name].poses.append(pose)
                    self.paths[name].poses=self.paths[name].poses[-2000:]
        if any(self.collisions.values()): self.reason='collision';self.finished=True
        if any(s and s.get('invalid') for s in self.states.values()):self.reason='invalid_counter';self.finished=True
        done = all_finished(self.states,self.names,self.target)
        stopped = all(m is not None and abs(m.twist.twist.linear.x)<.05 and
                      abs(self.sim-stamp_ns(m.header.stamp)/1e9)<.1 for m in self.odom.values())
        if done and stopped:
            if self.stopped_since is None:self.stopped_since=self.sim
            if self.sim-self.stopped_since>=4.:self.reason='completed';self.finished=True
        else:self.stopped_since=None

    def display(self):
        lines=[f'Daniel Bejarano | Sakhir | 4 vehiculos | {self.environment}']
        arr=MarkerArray()
        for i,c in enumerate(self.config['vehicles']):
            n=c['name'];s=self.states[n];laps=s['laps'] if s else []
            line=f'{n.upper()}: {len(laps)}/{self.target} | Actual: {s["current_lap_seconds"] if s else 0.:.2f} s'
            if laps:line+=f' | Mejor: {min(laps):.2f} s'
            lines.append(line+f' | Colision: {"SI" if self.collisions[n] else "NO"}')
            self.path_pub[n].publish(self.paths[n])
            m=self.odom[n]
            if m:
                label=Marker();label.header.frame_id='map';label.ns='fleet_names';label.id=i
                label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD;label.pose.orientation.w=1.
                label.pose.position.x=m.pose.pose.position.x+1.2;label.pose.position.y=m.pose.pose.position.y+1.2
                label.pose.position.z=.3;label.scale.z=1.3
                label.color.r,label.color.g,label.color.b=c['color'];label.color.a=1.;label.text=n.upper()
                arr.markers.append(label)
        hud=Marker();hud.header.frame_id='map';hud.ns='fleet_hud';hud.id=0
        hud.type=Marker.TEXT_VIEW_FACING;hud.action=Marker.ADD;hud.pose.orientation.w=1.
        hud.pose.position.x=30.;hud.pose.position.y=70.;hud.scale.z=2.1
        hud.color.r=.2;hud.color.g=.9;hud.color.b=1.;hud.color.a=1.;hud.text='\n'.join(lines)
        arr.markers.append(hud);self.markers.publish(arr)
        if self.sim-self.last_console>=5.:
            self.last_console=self.sim
            for n in self.names:
                m=self.odom[n]
                if m:
                    t=self.t[n];s=self.states[n]
                    print(f'{n.upper()} t={self.sim:.2f}s laps={len(s["laps"]) if s else 0}/{self.target} '
                          f'x={m.pose.pose.position.x:.2f} y={m.pose.pose.position.y:.2f} '
                          f'vx={m.twist.twist.linear.x:.3f}m/s scans={self.stored[t["scan"]]}/{self.counts[t["scan"]]} '
                          f'collision={self.collisions[n]}',flush=True)
        progress={'sim_seconds':self.sim,'laps':{n:len(s['laps']) if s else 0 for n,s in self.states.items()},
                  'collisions':self.collisions,'wall_seconds':time.monotonic()-self.started_wall}
        temporary=self.out/'progress_live.tmp';temporary.write_text(json.dumps(progress)+'\n')
        temporary.replace(self.out/'progress_live.json')
        if time.monotonic()-self.started_wall>self.timeout:self.reason='wall_timeout';self.finished=True

    def close(self):
        for f in self.files.values():f.close()
        result={'runtime':'native ROS 2 Humble / DDS','agent_count':4,'environment':self.environment,
                'completed':self.reason=='completed' and not any(self.collisions.values()),
                'reason':self.reason,'vehicles':self.states,'collisions':self.collisions,
                'origins':self.origins,'received_messages':self.counts,'stored_messages':self.stored,
                'sim_seconds':self.sim,'target_laps':self.target,
                'stopped_sim_seconds':None if self.stopped_since is None else self.sim-self.stopped_since,
                'wall_seconds':time.monotonic()-self.started_wall,
                'finish_protocol':'Each car completes target full laps from its own start gate; extra laps retained; simultaneous guided stop and four stopped simulation seconds.'}
        result.update(recording_metadata(self.stride,self.scan_topics,self.header_topics))
        del self.writer
        (self.out/'summary_fleet.json').write_text(json.dumps(result,indent=2)+'\n')
        print('MONITOR_END '+json.dumps({'completed':result['completed'],'reason':self.reason,
              'laps':{n:len(s['laps']) if s else 0 for n,s in self.states.items()}}),flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True);p.add_argument('--out',type=Path,required=True)
    p.add_argument('--environment',choices=('free','obstacles'),required=True)
    p.add_argument('--timeout',type=float,default=3600.);p.add_argument('--scan-stride',type=positive_stride,default=1)
    a,ros=p.parse_known_args();rclpy.init(args=ros)
    node=FleetMonitor(load_config(a.config),a.environment,a.out,a.timeout,a.scan_stride)
    try:
        while rclpy.ok() and not node.finished:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:node.reason='interrupted'
    except Exception:
        node.reason='error';raise
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__ == '__main__':main()
