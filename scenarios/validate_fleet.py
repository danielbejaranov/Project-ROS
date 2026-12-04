"""Audit a CLOSED four-car ROS bag: laps, route, collisions, stop and telemetry."""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import sys
import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool,Float64
from rosgraph_msgs.msg import Clock

PROJECT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PROJECT));sys.path.insert(0,str(PROJECT/'ros2_validation'))
from scenarios.fleet_common import load_config,topics
from scenarios.fleet_presentation import FleetOvertakes
from scenarios.validate_static import coverage
from daniel_gap.core import LapCounter
from validate_run import map_regions,grid_coordinates
from validate_recording import audit as audit_recording,require_closed


def audit(run,map_yaml):
    require_closed(run)
    config=load_config(run.parent/'fleet.yaml')
    manifest=json.loads((run.parent/'manifest.json').read_text())
    summary=json.loads((run/'summary_fleet.json').read_text())
    names=[c['name'] for c in config['vehicles']];target=config['target_laps']
    passes=FleetOvertakes(names)
    environment=config['environment'];profile=config['profiles'][environment]
    regions,info=map_regions(map_yaml)
    r,c=grid_coordinates(*config['vehicles'][0]['start'][:2],info);track=regions[int(r),int(c)]
    assert track>0,'First start is not free track'
    data=audit_recording(run)
    data['auditor_sha256']=hashlib.sha256((PROJECT/'ros2_validation/validate_recording.py').read_bytes()).hexdigest()
    cars={};lookup={};counts={};pending={};paired=0;last_pair=None;stopped_since=None
    minimum_separation=math.inf;clock=None;backwards=0;finite=True
    for spec in config['vehicles']:
        n=spec['name'];rows=list(csv.DictReader((run/f'laps_{n}.csv').open()))
        cars[n]={'spec':spec,'counter':LapCounter(*spec['start']),
                 'csv_laps':[float(x['seconds']) for x in rows],
                 'indices':[int(x['lap']) for x in rows],'positions':[],
                 'origins':[],'first_pose':None,'flags':0,'final_speed':None,
                 'max_command_speed':0.,'max_command_steer':0.,'last_command':None}
        for key,topic in topics(n).items():lookup[topic]=(n,key)
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run/'rosbag'),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
    while reader.has_next():
        topic,encoded,_=reader.read_next();counts[topic]=counts.get(topic,0)+1
        if topic=='/clock':
            msg=deserialize_message(encoded,Clock);ns=msg.clock.sec*10**9+msg.clock.nanosec
            if clock is not None and ns<clock:backwards+=1
            clock=ns
        if topic not in lookup:continue
        name,kind=lookup[topic];car=cars[name]
        if kind=='collision':car['flags']+=int(deserialize_message(encoded,Bool).data)
        elif kind=='timing_origin':car['origins'].append(deserialize_message(encoded,Float64).data)
        elif kind=='drive':
            msg=deserialize_message(encoded,AckermannDriveStamped);speed=float(msg.drive.speed);steer=float(msg.drive.steering_angle)
            finite &= math.isfinite(speed) and math.isfinite(steer)
            car['max_command_speed']=max(car['max_command_speed'],abs(speed));car['max_command_steer']=max(car['max_command_steer'],abs(steer));car['last_command']=speed
        elif kind=='odom':
            msg=deserialize_message(encoded,Odometry);ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            stamp=ns/1e9;p=msg.pose.pose.position;q=msg.pose.pose.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));vx=float(msg.twist.twist.linear.x)
            finite &= all(math.isfinite(x) for x in (stamp,p.x,p.y,yaw,vx))
            sample=(stamp,float(p.x),float(p.y),yaw,vx)
            passes.add(name,ns,(float(p.x),float(p.y),yaw),vx)
            if car['first_pose'] is None:car['first_pose']=sample
            car['positions'].append(sample);car['counter'].update(p.x,p.y,stamp)
            car['final_speed']=vx
            pending.setdefault(ns,{})[name]=sample
            if len(pending[ns])==4:
                group=pending.pop(ns)
                if last_pair is None or ns>last_pair:
                    last_pair=ns;paired+=1
                    minimum_separation=min(minimum_separation,min(math.dist(group[a][1:3],group[b][1:3]) for a,b in itertools.combinations(names,2)))
                    if all(abs(s[4])<.05 for s in group.values()):
                        if stopped_since is None:stopped_since=stamp
                    else:stopped_since=None
            # Missing DDS samples cannot grow an unbounded pairing dictionary.
            if len(pending)>500:
                for old in sorted(pending)[:-100]:pending.pop(old)
    del reader
    checks={'four_physical_agents':manifest.get('agent_count')==summary.get('agent_count')==len(names)==4,
            'native_ros_runtime':manifest['native_modules']['rclpy']['path'].startswith('/opt/ros/humble/'),
            'no_physics_overrides':manifest.get('physics_overrides')=={},
            'summary_completed':summary.get('completed') is True,
            'manifest_completed_observation':manifest.get('status')=='completed' and bool(manifest.get('ended_utc')),
            'clock_monotonic':counts.get('/clock',0)>100 and backwards==0,
            'recorded_numbers_finite':bool(finite),'recording_integrity':data['passed'],
            'all_four_synchronised_odometry':paired>100,
            'map_image_unchanged':hashlib.sha256(Path(info['image']).read_bytes()).hexdigest()==manifest['map_image_sha256'],
            'map_yaml_unchanged':hashlib.sha256(map_yaml.read_bytes()).hexdigest()==manifest['map_yaml_sha256']}
    reference=yaml.safe_load((Path(__file__).with_name('static_obstacles.yaml')).read_text())
    if environment=='free':
        checks['official_obstacle_free_map']=manifest['map_image_sha256']==reference['source_image_sha256']
    else:
        derived=json.loads(map_yaml.with_suffix('.json').read_text())
        checks['exactly_five_static_obstacles']=derived['new_occupied_components']==len(derived['obstacles'])==5
        checks['audited_obstacle_map']=derived['output_png_sha256']==manifest['map_image_sha256']
    results={}
    for name,car in cars.items():
        t=topics(name);laps=car['csv_laps'];recount=car['counter'].times;state=summary['vehicles'][name]
        samples=np.asarray(car['positions']);rows,cols=grid_coordinates(samples[:,1],samples[:,2],info)
        h,w=regions.shape;inside=(rows>=0)&(cols>=0)&(rows<h)&(cols<w)
        on=np.zeros(len(samples),dtype=bool);on[inside]=regions[rows[inside].astype(int),cols[inside].astype(int)]==track
        visits=coverage([(s[0],s[1],s[2]) for s in car['positions']],car['origins'],laps,reference['obstacles'])
        first=car['first_pose'];start=car['spec']['start']
        checks.update({
            f'{name}_at_least_target_laps':len(laps)>=target,
            f'{name}_indices_sequential':car['indices']==list(range(1,len(laps)+1)),
            f'{name}_lap_times_positive':bool(laps) and all(math.isfinite(x) and x>0 for x in laps),
            f'{name}_all_actual_laps_recount_agrees':len(laps)==len(recount) and all(abs(a-b)<=.1 for a,b in zip(laps,recount)),
            f'{name}_csv_summary_agree':laps==state['laps'],
            f'{name}_counter_valid':not car['counter'].invalid and not state['invalid'],
            f'{name}_own_start_gate':first is not None and all(abs(first[i+1]-start[i])<1e-5 for i in range(3)),
            f'{name}_timing_origin':bool(car['origins']) and all(abs(o-first[0])<1e-8 for o in car['origins']),
            f'{name}_each_lap_full_route':len(visits)==len(laps) and all(v['passed_all_five_in_order'] for v in visits),
            f'{name}_all_centres_on_track':bool(len(on)) and bool(on.all()),
            f'{name}_collision_flags_present':counts.get(t['collision'],0)>100,
            f'{name}_no_collision_flags':car['flags']==0,
            f'{name}_scan_present':counts.get(t['scan'],0)>100,
            f'{name}_bounded_speed_commands':counts.get(t['drive'],0)>0 and car['max_command_speed']<=profile['max_speed']+1e-5,
            f'{name}_bounded_steering_commands':car['max_command_steer']<=.418901,
            f'{name}_final_command_zero':car['last_command']==0.,
            f'{name}_physically_stopped':car['final_speed'] is not None and abs(car['final_speed'])<.05})
        results[name]={'actual_lap_count':len(laps),'target_lap_count':target,'extra_lap_count':max(0,len(laps)-target),
            'lap_times':laps,'recount_times':recount,'best_first_target':min(laps[:target]) if laps else None,
            'outside_track':int((~on).sum()),'positive_collision_flags':car['flags'],'route_coverage':visits,
            'final_measured_vx':car['final_speed'],'max_command_speed':car['max_command_speed']}
    stopped=last_pair/1e9-stopped_since if last_pair is not None and stopped_since is not None else 0.
    checks['four_cars_stopped_four_sim_seconds']=stopped>=3.95
    if 'overtakes' in summary:
        checks['overtakes_recount_agrees']=passes.events==summary['overtakes']
        checks['overtake_counters_agree']=all(passes.counts(n)==summary['overtake_counts'][n] for n in names)
        event_file=run/'overtakes.jsonl'
        recorded=[json.loads(line) for line in event_file.read_text().splitlines()] if event_file.is_file() else None
        checks['overtake_event_file_agrees']=recorded==passes.events
    return {'passed':all(checks.values()),'checks':checks,'environment':environment,'target_laps':target,
        'vehicles':results,'recording_check_count':len(data['checks']),'recording_audit':data,'paired_samples':paired,
        'minimum_centre_separation':minimum_separation if math.isfinite(minimum_separation) else None,
        'stopped_sim_seconds_recounted':stopped,'map':info,
        'overtakes':passes.events,'overtake_counts':{n:passes.counts(n) for n in names},
        'auditor_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        'scope':'Received DDS evidence only. LapCounter and overtake replay share the live measurement algorithms. Route checks evaluate centres; contact claims use the motor flags for all four bodies. Zero overtakes is valid; overtakes are measured rather than scripted or required.'}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True)
    p.add_argument('--map-yaml',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise FileExistsError('Use a new audit output path')
    try:result=audit(a.run.resolve(),a.map_yaml.resolve())
    except Exception as e:result={'passed':False,'checks':{'audit_completed':False},'error':f'{type(e).__name__}: {e}'}
    a.output.write_text(json.dumps(result,indent=2)+'\n')
    print(f'fleet passed={result["passed"]} checks={sum(result["checks"].values())}/{len(result["checks"])}',flush=True)
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
