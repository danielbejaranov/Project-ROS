"""Run four real cars in Sakhir, with or without the five static obstacles."""
import argparse
import copy
from datetime import datetime, timezone
import importlib
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import time
import yaml

PROJECT=Path(__file__).resolve().parents[1]
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(PROJECT));sys.path.insert(0,str(PROJECT/'ros2_validation'))
from scenarios.fleet_common import DEFAULT_CONFIG, load_config, map_stem
from run_real_capture import Run, digest, positive
from capture_layout import (configure_capture_views,start_console,arrange_capture_windows,
                           close_capture_docks,record_audit_result,resolve_terminal)
from recording_policy import positive_stride


def configure_views(out, config, console, scale):
    base=yaml.safe_load((PROJECT/'ros2_validation/overview.rviz').read_text())
    original=base['Visualization Manager']['Displays']
    model=next(d for d in original if d['Class']=='rviz_default_plugins/RobotModel')
    scan=next(d for d in original if d['Class']=='rviz_default_plugins/LaserScan')
    displays=[d for d in original if d['Class']=='rviz_default_plugins/Map']
    for c in config['vehicles']:
        n=c['name'];rgb='; '.join(str(round(v*255)) for v in c['color'])
        robot=copy.deepcopy(model);robot.pop('Links',None);robot['Name']=n.upper()+' real robot'
        robot['Description Topic']['Value']=f'/{n}/robot_description';displays.append(robot)
        rays=copy.deepcopy(scan);rays['Name']=n.upper()+' real LiDAR';rays['Topic']['Value']=f'/{n}/scan'
        rays['Color Transformer']='FlatColor';rays['Color']=rgb;displays.append(rays)
        displays.append({'Class':'rviz_default_plugins/Path','Name':n.upper()+' measured path',
            'Enabled':True,'Value':True,'Topic':{'Value':f'/{n}/path','Depth':5,'Reliability Policy':'Reliable','Durability Policy':'Volatile','History Policy':'Keep Last'},
            'Line Style':'Lines','Line Width':.07,'Color':rgb,'Alpha':1.,'Buffer Length':1})
    displays.append({'Class':'rviz_default_plugins/MarkerArray','Name':'Four counters, timers and labels',
        'Enabled':True,'Value':True,'Namespaces':{},'Topic':{'Value':'/fleet/markers','Depth':5,
        'Reliability Policy':'Reliable','Durability Policy':'Volatile','History Policy':'Keep Last'}})
    if config['environment']=='obstacles':
        displays.append({'Class':'rviz_default_plugins/MarkerArray','Name':'Five physical obstacles',
            'Enabled':True,'Value':True,'Namespaces':{},'Topic':{'Value':'/obstacles/markers',
            'Depth':5,'Reliability Policy':'Reliable','Durability Policy':'Transient Local','History Policy':'Keep Last'}})
    base['Visualization Manager']['Displays']=displays
    overview=out/'fleet_overview.rviz';overview.write_text(yaml.safe_dump(base,sort_keys=False))
    follow=copy.deepcopy(base)
    follow['Visualization Manager']['Views']['Current'].update({'Target Frame':config['vehicles'][0]['name']+'/base_link','X':0.,'Y':0.,'Scale':scale,'Angle':0.})
    path=out/'fleet_follow.rviz';path.write_text(yaml.safe_dump(follow,sort_keys=False))
    return configure_capture_views(overview,path,console=console,follow_scale=scale)


def launch_text(out, config, map_yaml, overview, follow, descriptions):
    nodes=[f"Node(package='rviz2',executable='rviz2',name='rviz_fleet_overview',parameters=[{{'use_sim_time':True}}],arguments=['-d',{str(overview)!r}],output='screen')",
        f"Node(package='rviz2',executable='rviz2',name='rviz_fleet_follow',parameters=[{{'use_sim_time':True}}],arguments=['-d',{str(follow)!r}],output='screen')",
        f"Node(package='nav2_map_server',executable='map_server',name='map_server',parameters=[{{'yaml_filename':{str(map_yaml)!r},'topic':'map','frame_id':'map','use_sim_time':True}}],output='screen')",
        "Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_localization',parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server']}],output='screen')"]
    for name,description in descriptions.items():
        nodes.append(f"Node(package='robot_state_publisher',executable='robot_state_publisher',name='{name}_robot_state_publisher',parameters=[{{'use_sim_time':True,'robot_description':{description!r}}}],remappings=[('/robot_description','/{name}/robot_description')],output='screen')")
    return 'from launch import LaunchDescription\nfrom launch_ros.actions import Node\n\ndef generate_launch_description():\n    return LaunchDescription([\n        '+',\n        '.join(nodes)+'\n    ])\n'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--environment',choices=('free','obstacles'),required=True)
    p.add_argument('--out',type=Path,required=True);p.add_argument('--config',type=Path,default=DEFAULT_CONFIG)
    p.add_argument('--mode',choices=('lockstep','wall'),default='lockstep')
    p.add_argument('--target-laps',type=int,help='Override for smoke tests; official validation uses ten.')
    p.add_argument('--display',default=':210');p.add_argument('--domain',type=int,default=210)
    p.add_argument('--timeout-wall',type=positive,default=3600.);p.add_argument('--record-video',action='store_true')
    p.add_argument('--console-layout',action=argparse.BooleanOptionalAction,default=True)
    p.add_argument('--follow-scale',type=positive,default=35.)
    p.add_argument('--scan-stride',type=positive_stride,default=1)
    a=p.parse_args()
    if a.target_laps is not None and a.target_laps<1:p.error('--target-laps must be positive')
    if not a.display.startswith(':') or not a.display[1:].isdigit() or a.display in (':0',':1'):p.error('Use a private numbered display')
    if not 0<=a.domain<=232:p.error('ROS domain outside 0..232')
    number=a.display[1:]
    if Path(f'/tmp/.X11-unix/X{number}').exists() or Path(f'/tmp/.X{number}-lock').exists():raise RuntimeError('Private display already occupied')
    if a.console_layout:resolve_terminal()
    xvfb=os.environ.get('XVFB') or shutil.which('Xvfb')
    if not xvfb:raise RuntimeError('Install Xvfb or set XVFB to its executable')
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    if not Path(rclpy.__file__).resolve().is_relative_to(Path('/opt/ros/humble')):raise RuntimeError('Native ROS 2 Humble required')
    cfg=load_config(a.config);cfg['environment']=a.environment
    if a.target_laps is not None:cfg['target_laps']=a.target_laps
    stem=map_stem(a.environment);map_yaml=stem.with_suffix('.yaml');image=stem.with_suffix('.png')
    if not map_yaml.is_file() or not image.is_file():raise FileNotFoundError('Prepare the Sakhir maps according to scenarios/README.md')
    # Check all starts against the recorded track and physical vehicle clearance.
    from validate_run import map_regions,grid_coordinates
    from scipy.ndimage import distance_transform_edt
    regions,info=map_regions(map_yaml);distance=distance_transform_edt(regions>0)*info['resolution']
    for c in cfg['vehicles']:
        r,col=grid_coordinates(*c['start'][:2],info);r,col=int(r),int(col)
        if not (0<=r<regions.shape[0] and 0<=col<regions.shape[1] and distance[r,col]>.35):
            raise ValueError(f'{c["name"]} start does not have 0.35m free clearance')
    out=a.out.resolve();out.mkdir(parents=True,exist_ok=False)
    for d in ('logs','run','ros_logs'):(out/d).mkdir()
    config=out/'fleet.yaml';config.write_text(yaml.safe_dump(cfg,sort_keys=False))
    template=(Path(get_package_share_directory('f1tenth_gym_ros'))/'launch/ego_racecar.xacro').read_text()
    descriptions={}
    for c in cfg['vehicles']:
        text=template.replace('value="ego_racecar"',f'value="{c["name"]}"')
        text=text.replace('0.3 0.57 1. 1.',' '.join(map(str,c['color']))+' 1.')
        source=out/(c['name']+'.xacro');source.write_text(text)
        descriptions[c['name']]=subprocess.check_output(['xacro',str(source)],text=True)
    overview,follow=configure_views(out,cfg,a.console_layout,a.follow_scale)
    launch=out/'fleet_infrastructure.launch.py';launch.write_text(launch_text(out,cfg,map_yaml,overview,follow,descriptions))
    env=os.environ.copy();env.update(ROS_DOMAIN_ID=str(a.domain),ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(out/'ros_logs'),
        DISPLAY=a.display,LIBGL_ALWAYS_SOFTWARE='1',QT_QPA_PLATFORM='xcb',PYTHONUNBUFFERED='1')
    env.setdefault('RMW_IMPLEMENTATION','rmw_fastrtps_cpp')
    modules={}
    for name in ('rclpy','f110_gym.envs.f110_env','daniel_gap.fast_core','daniel_gap.obstacle_core'):
        path=Path(importlib.import_module(name).__file__).resolve();modules[name]={'path':str(path),'sha256':digest(path)}
    manifest={'started_utc':datetime.now(timezone.utc).isoformat(),'status':'starting','agent_count':4,'mode':a.mode,
        'environment':a.environment,'controller_config':cfg,'map_yaml':str(map_yaml),'map_yaml_sha256':digest(map_yaml),
        'map_image':str(image),'map_image_sha256':digest(image),'physics_overrides':{},'native_modules':modules,
        'source_sha256':{f.name:digest(f) for f in HERE.glob('*fleet*.py')},
        'display':a.display,'domain':a.domain,'scan_stride':a.scan_stride,'follow_scale':a.follow_scale,
        'video_source':'actual RViz X11 framebuffer','video_requested':a.record_video,
        'timing_note':'Simulation /clock lap times; lockstep video preserves actual wall capture duration.'}
    def save():(out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    run=Run(out,env);started=time.monotonic();error=None;audit_code=None;save()
    try:
        run.start('xvfb',[xvfb,a.display,'-screen','0','1920x1080x24','-ac','-nolisten','tcp','-noreset'])
        deadline=time.monotonic()+10
        while not Path(f'/tmp/.X11-unix/X{number}').exists():
            if time.monotonic()>deadline:raise TimeoutError('Xvfb startup')
            run.pause(.1)
        monitor=run.start('monitor',[sys.executable,str(HERE/'fleet_monitor.py'),'--config',str(config),
            '--environment',a.environment,'--out',str(out/'run'),'--timeout',str(a.timeout_wall),'--scan-stride',str(a.scan_stride)])
        run.pause(1.)
        run.start('infrastructure',['ros2','launch',str(launch)])
        run.start('bridge',[sys.executable,str(HERE/'fleet_bridge.py'),'--config',str(config),'--map-stem',str(stem),'--mode',a.mode])
        if a.environment=='obstacles':
            run.start('obstacle_labels',[sys.executable,str(HERE/'obstacle_markers.py'),str(HERE/'static_obstacles.yaml')])
        run.pause(8.)
        hint=shlex.join(['./start_ros2.sh','exec','python3','scenarios/run_fleet.py',*sys.argv[1:]])
        if a.console_layout:
            start_console(run,out,PROJECT,hint,mode=a.mode,log_names=('monitor.log','controllers.log','audit_result.log'))
            run.pause(1.)
        arrange_capture_windows(a.display,console=a.console_layout);close_capture_docks(a.display)
        manifest['capture_layout']=arrange_capture_windows(a.display,console=a.console_layout)
        run.pause(1.)
        subprocess.run(['ffmpeg','-nostdin','-v','error','-y','-f','x11grab','-video_size','1920x1080','-i',a.display+'.0','-frames:v','1',str(out/'preflight.png')],env=env,check=True,timeout=20)
        if a.record_video:
            run.start('capture',['ffmpeg','-nostdin','-hide_banner','-nostats','-f','x11grab','-framerate','15',
                '-video_size','1920x1080','-i',a.display+'.0','-an','-c:v','libx264','-threads','2','-preset','veryfast',
                '-crf','23','-pix_fmt','yuv420p','-movflags','+faststart',str(out/'evidencia_fleet_ros2_rviz.mp4')])
            run.pause(.5)
        run.start('controllers',[sys.executable,str(HERE/'fleet_controller.py'),'--config',str(config),
            '--environment',a.environment,'--out',str(out/'run'),'--ros-args','-p','use_sim_time:=true'])
        manifest['status']='running';manifest['commands']=run.records;save();next_progress=0.
        while monitor.poll() is None:
            if time.monotonic()-started>a.timeout_wall:raise TimeoutError('Four-car wall timeout')
            for name,proc in run.processes:
                if name!='monitor' and proc.poll() is not None:raise RuntimeError(f'{name} exited {proc.returncode}')
            if time.monotonic()>next_progress:
                path=out/'run/progress_live.json'
                print('FLEET_PROGRESS '+(path.read_text().strip() if path.exists() else 'waiting'),flush=True)
                next_progress=time.monotonic()+30
            time.sleep(.2)
        summary=json.loads((out/'run/summary_fleet.json').read_text());manifest['summary']=summary
        manifest['status']='completed' if summary['completed'] else 'incomplete'
        manifest['ended_utc']=datetime.now(timezone.utc).isoformat();save()
        if not summary['completed']:raise RuntimeError('Incomplete fleet run: '+str(summary['reason']))
        with (out/'logs/audit.log').open('w') as log:
            audit_code=subprocess.run([sys.executable,str(HERE/'validate_fleet.py'),'--run',str(out/'run'),
                '--map-yaml',str(map_yaml),'--output',str(out/'checks_fleet.json')],env=env,stdout=log,stderr=subprocess.STDOUT).returncode
        manifest['audit_exit']=audit_code;save()
        passed=record_audit_result(out,out/'checks_fleet.json',audit_code)
        if a.console_layout or a.record_video:time.sleep(4.)
        if not passed:raise RuntimeError('Fleet rosbag audit failed; see checks_fleet.json')
    except KeyboardInterrupt:error='interrupted';manifest.update(status='interrupted',error=error)
    except Exception as e:error=f'{type(e).__name__}: {e}';manifest.update(status='failed',error=error);print(error,flush=True)
    finally:
        manifest['commands']=run.records;manifest['process_exit']=run.stop();manifest['wall_seconds']=time.monotonic()-started
        manifest['ended_utc']=datetime.now(timezone.utc).isoformat();save()
    return 0 if not error and audit_code==0 else 1


if __name__=='__main__':raise SystemExit(main())
