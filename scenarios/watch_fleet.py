"""Open the actual live RViz/four-console framebuffer on the user's desktop."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=Path,required=True,help='Execution folder containing manifest.json')
    p.add_argument('--width',type=int,default=1440)
    a=p.parse_args()
    if not 640<=a.width<=3840:p.error('--width must be in 640..3840')
    manifest=json.loads((a.run/'manifest.json').read_text())
    display=manifest['display']
    if not (display.startswith(':') and display[1:].isdigit()) or display in (':0',':1'):
        raise ValueError('The source must be a private fleet display')
    if manifest.get('process_exit') or not Path('/tmp/.X11-unix/X'+display[1:]).exists():
        raise RuntimeError('This execution has closed; open its recorded video instead')
    if not os.environ.get('DISPLAY'):raise RuntimeError('Run this viewer from a graphical desktop terminal')
    binary=shutil.which('ffplay')
    if not binary:raise RuntimeError('Install ffmpeg (including ffplay) to view the private display')
    return subprocess.call([binary,'-hide_banner','-loglevel','warning','-f','x11grab',
        '-framerate','12','-video_size','1920x1080','-i',display+'.0',
        '-window_title',f'Project-ROS | {manifest["environment"]} | RViz y cuatro consolas en vivo',
        '-x',str(a.width),'-y',str(round(a.width*1080/1920)),'-an'])


if __name__=='__main__':raise SystemExit(main())
