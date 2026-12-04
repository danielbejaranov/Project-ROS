"""One real top-down RViz and four per-car live log terminals."""
import ctypes
from pathlib import Path
import shlex
from ros2_validation.capture_layout import resolve_terminal

RVIZ_RECT = (960, 0, 960, 1080)
CONSOLE_RECTS = ((0,0,480,540),(480,0,480,540),(0,540,480,540),(480,540,480,540))


def start_car_consoles(run, out, config, mode):
    for car,rect in zip(config['vehicles'],CONSOLE_RECTS):
        name=car['name'];log=out/'logs'/f'{name}.log';log.touch(exist_ok=True)
        audit=out/'logs/audit_result.log';audit.touch(exist_ok=True)
        script=out/f'console_{name}.sh'
        lines=['#!/usr/bin/env bash','set -euo pipefail',
            "printf '%s\\n' "+shlex.quote(f'{name.upper()} | ROS 2 Humble | {mode}'),
            "printf '%s\\n' 'Odometria real /map, metros y segundos.'",
            "printf '%s\\n' 'Adelantamientos: medicion, no maniobra guiada.'",
            'cd -- '+shlex.quote(str(out/'logs')),
            'exec tail -n 18 -F -- '+shlex.quote(log.name)+' audit_result.log']
        script.write_text('\n'.join(lines)+'\n')
        color='#%02x%02x%02x'%tuple(round(255*x) for x in car['color'])
        run.start('terminal_'+name,[resolve_terminal(),'-ut','-u8','-T',f'Project-ROS | consola {name}',
            '-bg','#071019','-fg',color,'-fa','Monospace','-fs','10','-sb','-sl','5000',
            '-geometry',f'56x32+{rect[0]}+{rect[1]}','-e','/bin/bash',str(script)])


def arrange_fleet_windows(display_name, names, console=True):
    if not (display_name.startswith(':') and display_name[1:].isdigit()) or display_name in (':0',':1'):
        raise ValueError('Layout changes require a private numbered X display')
    x=ctypes.CDLL('libX11.so.6');window=ctypes.c_ulong
    x.XOpenDisplay.argtypes=[ctypes.c_char_p];x.XOpenDisplay.restype=ctypes.c_void_p
    x.XDefaultRootWindow.argtypes=[ctypes.c_void_p];x.XDefaultRootWindow.restype=window
    x.XQueryTree.argtypes=[ctypes.c_void_p,window,ctypes.POINTER(window),ctypes.POINTER(window),ctypes.POINTER(ctypes.POINTER(window)),ctypes.POINTER(ctypes.c_uint)]
    x.XFetchName.argtypes=[ctypes.c_void_p,window,ctypes.POINTER(ctypes.c_void_p)]
    x.XGetGeometry.argtypes=[ctypes.c_void_p,window,ctypes.POINTER(window),ctypes.POINTER(ctypes.c_int),ctypes.POINTER(ctypes.c_int),ctypes.POINTER(ctypes.c_uint),ctypes.POINTER(ctypes.c_uint),ctypes.POINTER(ctypes.c_uint),ctypes.POINTER(ctypes.c_uint)]
    x.XMoveResizeWindow.argtypes=[ctypes.c_void_p,window,ctypes.c_int,ctypes.c_int,ctypes.c_uint,ctypes.c_uint]
    x.XStoreName.argtypes=[ctypes.c_void_p,window,ctypes.c_char_p]
    x.XRaiseWindow.argtypes=[ctypes.c_void_p,window]
    x.XFlush.argtypes=[ctypes.c_void_p];x.XFree.argtypes=[ctypes.c_void_p];x.XCloseDisplay.argtypes=[ctypes.c_void_p]
    handle=x.XOpenDisplay(display_name.encode())
    if not handle:raise RuntimeError('Cannot open private fleet display')
    try:
        root=x.XDefaultRootWindow(handle);rr=window();parent=window();children=ctypes.POINTER(window)();count=ctypes.c_uint()
        if not x.XQueryTree(handle,root,ctypes.byref(rr),ctypes.byref(parent),ctypes.byref(children),ctypes.byref(count)):
            raise RuntimeError('Cannot query fleet windows')
        ids=[int(children[i]) for i in range(count.value)]
        if children:x.XFree(children)
        found=[]
        for identifier in ids:
            pointer=ctypes.c_void_p()
            if x.XFetchName(handle,identifier,ctypes.byref(pointer)) and pointer.value:
                title=ctypes.string_at(pointer).decode('utf-8',errors='replace');x.XFree(pointer)
                px,py=ctypes.c_int(),ctypes.c_int();w,h,border,depth=[ctypes.c_uint() for _ in range(4)]
                if x.XGetGeometry(handle,identifier,ctypes.byref(rr),ctypes.byref(px),ctypes.byref(py),ctypes.byref(w),ctypes.byref(h),ctypes.byref(border),ctypes.byref(depth)) and w.value>200 and h.value>150:
                    found.append((identifier,title))
        rviz=[item for item in found if 'rviz' in item[1].lower()]
        if len(rviz)!=1:raise RuntimeError(f'Expected one fleet RViz, found {found}')
        placements=[(rviz[0],RVIZ_RECT if console else (0,0,1920,1080),'Project-ROS | vista cenital RViz')]
        if console:
            for name,rect in zip(names,CONSOLE_RECTS):
                terminals=[item for item in found if item[1]==f'Project-ROS | consola {name}']
                if len(terminals)!=1:raise RuntimeError(f'Missing unique console for {name}: {found}')
                placements.append((terminals[0],rect,terminals[0][1]))
        result=[]
        for (identifier,_),rect,title in placements:
            x.XMoveResizeWindow(handle,identifier,*rect);x.XStoreName(handle,identifier,title.encode());x.XRaiseWindow(handle,identifier)
            result.append({'window_id':identifier,'title':title,'rectangle':list(rect)})
        x.XFlush(handle);return result
    finally:x.XCloseDisplay(handle)
