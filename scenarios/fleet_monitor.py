"""Receive and record all four cars; publish measured paths and live RViz HUD."""
import argparse
import csv
import copy
import json
import math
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
from geometry_msgs.msg import PoseStamped, Point, TransformStamped
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool, String, Float64
from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scenarios.fleet_common import load_config, topics, all_finished
from scenarios.fleet_presentation import FadingTrail, FleetOvertakes
from ros2_validation.recording_policy import (TELEMETRY_COLUMNS, positive_stride,
    selected_scan, bag_timestamp_ns, stamp_ns, telemetry_row, recording_metadata)


class FleetMonitor(Node):
    def __init__(self, config, environment, out, timeout, scan_stride, trail_seconds=12.):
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
        self.trails = {n:FadingTrail(trail_seconds) for n in self.names}
        self.passes = FleetOvertakes(self.names)
        self.camera = TransformBroadcaster(self)
        self.camera_xy = None
        self.car_logs = {}
        self.scan_topics = frozenset(t['scan'] for t in self.t.values())
        self.header_topics = self.scan_topics | frozenset(t['odom'] for t in self.t.values())
        self.counts, self.stored, self.paths, self.files, self.csv, self.path_pub = {}, {}, {}, {}, {}, {}
        self.markers = self.create_publisher(MarkerArray, '/fleet/markers', 10)
        out.mkdir(parents=True, exist_ok=True)
        log_dir=out.parent/'logs';log_dir.mkdir(parents=True,exist_ok=True)
        for n in self.names:
            self.car_logs[n]=(log_dir/f'{n}.log').open('w',buffering=1)
            self.car_logs[n].write(f'{n.upper()} | {environment} | sensores y odometria propios\n'
                'Confirmacion: detras <-1m, delante >1m durante 0.5s.\n'
                'Misma direccion, distancia <10m, lateral <3.5m.\n'
                'Sin adelantamiento confirmado, el contador es cero.\n')
        self.events_file=(out/'overtakes.jsonl').open('w',buffering=1)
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
                ns=stamp_ns(msg.header.stamp);p=msg.pose.pose.position;q=msg.pose.pose.orientation
                yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                events=self.passes.add(name,ns,(p.x,p.y,yaw),msg.twist.twist.linear.x)
                for a,b,detail in self.passes.changes:
                    self.car_logs[a].write(f'FASE t={detail["stamp"]:.2f}s frente a {b.upper()}: {detail["phase"]}\n'
                        f'  long={detail["along"]:+.2f} lat={detail["lateral"]:+.2f} m\n')
                for event in events:
                    self.events_file.write(json.dumps(event)+'\n')
                    a,b=event['overtaker'],event['overtaken'];s=event['confirmed']
                    text=(f'CONFIRMADO t={s["sim_time"]:.2f}s: {a.upper()} adelanta a {b.upper()}\n'
                          f'  longitudinal={s["relative_longitudinal"]:+.2f}m '
                          f'lateral={s["relative_lateral"]:+.2f}m\n'
                          f'  distancia centros={s["centre_distance"]:.2f}m; sostenido >=0.5s\n')
                    for n in (a,b):self.car_logs[n].write(text)
                    print(text.strip(),flush=True)
                if self.counts[topic] % 10 == 1:
                    laps = len(self.states[name]['laps']) if self.states[name] else 0
                    self.csv[name].writerow(telemetry_row(msg,self.commands[name],laps))
                if self.counts[topic] % 10 == 1:
                    self.trails[name].add(ns/1e9,p.x,p.y)
                    if not self.paths[name].poses or ns>stamp_ns(self.paths[name].poses[-1].header.stamp):
                        pose=PoseStamped();pose.header=msg.header;pose.pose=msg.pose.pose
                        self.paths[name].header=msg.header;self.paths[name].poses.append(pose)
                    cutoff=ns/1e9-self.trails[name].seconds
                    self.paths[name].poses=[v for v in self.paths[name].poses if stamp_ns(v.header.stamp)/1e9>cutoff]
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
        measured=[m.pose.pose.position for m in self.odom.values() if m is not None]
        if len(measured)==len(self.names):
            centre=(sum(p.x for p in measured)/len(measured),sum(p.y for p in measured)/len(measured))
            self.camera_xy=centre if self.camera_xy is None else tuple(.2*b+.8*a for a,b in zip(self.camera_xy,centre))
            tf=TransformStamped();tf.header.frame_id='map';tf.header.stamp.sec=self.clock_ns//10**9;tf.header.stamp.nanosec=self.clock_ns%10**9
            tf.child_frame_id='fleet/view';tf.transform.translation.x,tf.transform.translation.y=self.camera_xy
            tf.transform.rotation.w=1.;self.camera.sendTransform(tf)
        for i,c in enumerate(self.config['vehicles']):
            n=c['name'];s=self.states[n];laps=s['laps'] if s else []
            line=f'{n.upper()}: {len(laps)}/{self.target} | Actual: {s["current_lap_seconds"] if s else 0.:.2f} s'
            if laps:line+=f' | Mejor: {min(laps):.2f} s'
            lines.append(line+f' | Colision: {"SI" if self.collisions[n] else "NO"}')
            self.path_pub[n].publish(self.paths[n])
            for bucket,segments in enumerate(self.trails[n].segments(self.sim)):
                trail=Marker();trail.header.frame_id='map';trail.ns='trail_'+n;trail.id=bucket
                trail.type=Marker.LINE_LIST;trail.action=Marker.ADD if segments else Marker.DELETE
                trail.pose.orientation.w=1.;trail.scale.x=.055
                trail.color.r,trail.color.g,trail.color.b=c['color'];trail.color.a=self.trails[n].alpha(bucket)
                for a,b in segments:
                    for x,y in (a,b):trail.points.append(Point(x=float(x),y=float(y),z=.03))
                arr.markers.append(trail)
            m=self.odom[n]
            if m:
                label=Marker();label.header.frame_id='map';label.ns='fleet_names';label.id=i
                label.type=Marker.TEXT_VIEW_FACING;label.action=Marker.ADD;label.pose.orientation.w=1.
                label.pose.position.x=m.pose.pose.position.x+.7;label.pose.position.y=m.pose.pose.position.y+.7
                label.pose.position.z=.3;label.scale.z=.65
                label.color.r,label.color.g,label.color.b=c['color'];label.color.a=1.;label.text=n.upper()
                arr.markers.append(label)
                arrow=Marker();arrow.header.frame_id='map';arrow.ns='fleet_heading';arrow.id=i
                arrow.type=Marker.ARROW;arrow.action=Marker.ADD;arrow.pose=copy.deepcopy(m.pose.pose)
                arrow.pose.position.z=.12;arrow.scale.x=1.;arrow.scale.y=.3;arrow.scale.z=.3
                arrow.color.r,arrow.color.g,arrow.color.b=c['color'];arrow.color.a=1.
                arr.markers.append(arrow)
        hud=Marker();hud.header.frame_id='fleet/view';hud.ns='fleet_hud';hud.id=0
        hud.type=Marker.TEXT_VIEW_FACING;hud.action=Marker.ADD;hud.pose.orientation.w=1.
        hud.pose.position.x=0.;hud.pose.position.y=29.;hud.scale.z=.7
        hud.color.r=.1;hud.color.g=.1;hud.color.b=.1;hud.color.a=1.;hud.text='\n'.join(lines)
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
                    counts=self.passes.counts(n)
                    self.car_logs[n].write(f'\n{n.upper()} t={self.sim:.2f}s | vuelta {len(s["laps"]) if s else 0}/{self.target}\n'
                        f'pos=({m.pose.pose.position.x:.2f}, {m.pose.pose.position.y:.2f}) m\n'
                        f'v medida={m.twist.twist.linear.x:.3f} | orden={self.commands[n]:.3f} m/s\n'
                        f'Adelanta: {counts["made"]} | Adelantado: {counts["received"]}\n'
                        f'Colision: {"SI" if self.collisions[n] else "NO"}\n')
                    interactions=self.passes.interactions(n,self.sim)
                    if not interactions:self.car_logs[n].write('Sin otro coche proximo en igual direccion.\n')
                    for other,detail in interactions:
                        self.car_logs[n].write(f'Frente a {other.upper()}: {detail["phase"]}\n'
                            f'  long={detail["along"]:+.2f} lat={detail["lateral"]:+.2f} m\n'
                            f'  distancia={detail["distance"]:.2f}m dv={detail["relative_vx"]:+.2f}m/s\n')
        progress={'sim_seconds':self.sim,'laps':{n:len(s['laps']) if s else 0 for n,s in self.states.items()},
                  'collisions':self.collisions,'overtakes':{n:self.passes.counts(n) for n in self.names},
                  'wall_seconds':time.monotonic()-self.started_wall}
        temporary=self.out/'progress_live.tmp';temporary.write_text(json.dumps(progress)+'\n')
        temporary.replace(self.out/'progress_live.json')
        if time.monotonic()-self.started_wall>self.timeout:self.reason='wall_timeout';self.finished=True

    def close(self):
        for f in self.files.values():f.close()
        self.events_file.close()
        for n,f in self.car_logs.items():
            f.write(f'FIN: {self.reason} | {json.dumps(self.passes.counts(n))}\n');f.close()
        result={'runtime':'native ROS 2 Humble / DDS','agent_count':4,'environment':self.environment,
                'completed':self.reason=='completed' and not any(self.collisions.values()),
                'reason':self.reason,'vehicles':self.states,'collisions':self.collisions,
                'origins':self.origins,'received_messages':self.counts,'stored_messages':self.stored,
                'sim_seconds':self.sim,'target_laps':self.target,
                'stopped_sim_seconds':None if self.stopped_since is None else self.sim-self.stopped_since,
                'wall_seconds':time.monotonic()-self.started_wall,
                'overtakes':self.passes.events,'overtake_counts':{n:self.passes.counts(n) for n in self.names},
                'trail_seconds':next(iter(self.trails.values())).seconds,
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
    p.add_argument('--trail-seconds',type=float,default=12.)
    a,ros=p.parse_known_args();rclpy.init(args=ros)
    node=FleetMonitor(load_config(a.config),a.environment,a.out,a.timeout,a.scan_stride,a.trail_seconds)
    try:
        while rclpy.ok() and not node.finished:rclpy.spin_once(node,timeout_sec=.1)
    except KeyboardInterrupt:node.reason='interrupted'
    except Exception:
        node.reason='error';raise
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__ == '__main__':main()
