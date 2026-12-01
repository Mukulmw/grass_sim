#!/usr/bin/env python3
"""Record one loop of the portal demo as a video, without a screen recorder.

    python3 ~/grass_sim/src/grass_portal_viz/tools/record.py                       # media/portal_demo.mp4
    python3 ~/grass_sim/src/grass_portal_viz/tools/record.py --view Front --out ~/Videos/front.webm
    python3 ~/grass_sim/src/grass_portal_viz/tools/record.py --speed 2 --seconds 30

Starts the demo paused (no control window) with an RViz config that shows only the 3D view in the chosen
saved view, grabs the RViz window with GStreamer (ximagesrc), presses 'play' and stops at the end of the
loop. Output format by file extension: .mp4 / .mkv (H.264), .webm (VP8, converted after recording).
Needs: an X11/XWayland desktop, xwininfo, GStreamer good + ugly plugins (ximagesrc, videocrop, x264enc,
vp8enc), python3-numpy, python3-pil, python3-yaml. Keep the RViz window uncovered while recording.
"""

import argparse
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

PKG_DIR = Path(__file__).resolve().parents[1]          # src/grass_portal_viz
WS = PKG_DIR.parents[1]                                # the colcon workspace
H264 = ['x264enc', 'speed-preset=faster', 'pass=qual', 'quantizer=22', '!', 'video/x-h264,profile=high']
MUXERS = {'.mp4': 'mp4mux', '.mkv': 'matroskamux', '.webm': None}     # .webm: H.264 capture, then VP8
VP8 = ['vp8enc', 'deadline=1', 'cpu-used=4', 'threads=4', 'end-usage=vbr', 'target-bitrate=1500000',
       'keyframe-max-dist=125', '!', 'webmmux']


def ros_distro():
    for distro in ('jazzy', 'humble'):
        if Path(f'/opt/ros/{distro}/setup.bash').exists():
            return distro
    sys.exit('no ROS 2 installation found in /opt/ros')


def ros_shell(cmd):
    """bash command line with ROS and the workspace sourced."""
    return ['bash', '-c', f'source /opt/ros/{ros_distro()}/setup.bash && source "{WS}/install/setup.bash" '
                          f'&& {cmd}']


# publishes each stdin line on /portal_demo/command; started early, so 'play' arrives without delay
COMMANDER = """
import sys, rclpy
from std_msgs.msg import String
rclpy.init()
node = rclpy.create_node('portal_record')
pub = node.create_publisher(String, 'portal_demo/command', 10)
for line in sys.stdin:
    pub.publish(String(data=line.strip()))
    rclpy.spin_once(node, timeout_sec=0.05)
"""


def capture_config(view, path):
    """portal.rviz with `view` as the current view and no panels: the window shows only the 3D view."""
    cfg = yaml.safe_load(open(PKG_DIR / 'config' / 'portal.rviz'))
    vm = cfg['Visualization Manager']
    saved = {v['Name']: v for v in vm['Views']['Saved']}
    if view not in saved:
        sys.exit(f'unknown view {view!r}, choose from {", ".join(saved)}')
    vm['Views']['Current'] = dict(saved[view], Name='Current View')
    cfg['Panels'] = []
    cfg['Window Geometry'].update({'Width': 1920, 'Height': 1040, 'X': 0, 'Y': 0})
    if view == 'Side':      # the status text would float behind the scene in the side view
        for d in vm['Displays']:
            if d.get('Name') == 'Live':
                d['Namespaces'] = {'status': False}
    yaml.safe_dump(cfg, open(path, 'w'), sort_keys=False)


def wait_for(predicate, timeout, what):
    end = time.time() + timeout
    while time.time() < end:
        result = predicate()
        if result:
            return result
        time.sleep(0.5)
    raise RuntimeError(f'timed out waiting for {what}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--view', default='Overview', help='saved RViz view: Overview, Front or Side')
    ap.add_argument('--out', default=str(PKG_DIR / 'media' / 'portal_demo.mp4'), help='.mp4, .mkv or .webm')
    ap.add_argument('--speed', type=float, default=1.0, help='demo speed factor (0.1 ... 5)')
    ap.add_argument('--seconds', type=float, help='record this long instead of one full loop')
    ap.add_argument('--fps', type=int, default=25)
    ap.add_argument('--domain', default='87', help='ROS_DOMAIN_ID, separate from other ROS programs')
    args = ap.parse_args()
    out = Path(args.out).expanduser().resolve()
    if out.suffix not in MUXERS:
        sys.exit(f'unsupported format {out.suffix!r}: use {", ".join(MUXERS)}')

    tmp = Path(tempfile.mkdtemp(prefix='portal_record_'))
    cfg = tmp / f'portal_record_{args.view}.rviz'
    capture_config(args.view, cfg)
    log_path = tmp / 'launch.log'
    env = dict(os.environ, ROS_DOMAIN_ID=args.domain, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')
    print(f'starting the demo (log: {log_path}) ...', flush=True)
    launch = subprocess.Popen([str(WS / 'run_portal.sh'), 'gui:=false', 'autostart:=false', f'rviz_config:={cfg}'],
                              env=env, stdout=open(log_path, 'w'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    rec = commander = None
    try:
        def window():
            tree = subprocess.run(['xwininfo', '-root', '-tree'], capture_output=True, text=True).stdout
            ids = [ln.split()[0] for ln in tree.splitlines() if f'{cfg.name} - RViz' in ln]
            return ids[0] if ids else None

        def log():
            return log_path.read_text(errors='replace')

        wid = wait_for(window, 120, 'the RViz window')
        wait_for(lambda: "paused, send 'play'" in log(), 60, 'the demo node')
        commander = subprocess.Popen(ros_shell(f"python3 -c \"{COMMANDER}\""), env=env, stdin=subprocess.PIPE,
                                     text=True, start_new_session=True)
        time.sleep(3.0)                                  # let RViz render the scene, the commander connect

        def send(cmd):
            commander.stdin.write(cmd + '\n')
            commander.stdin.flush()

        send(f'speed {args.speed}')

        src = ['ximagesrc', f'xid={wid}', 'use-damage=false', 'show-pointer=false']
        frame = tmp / 'frame.png'
        grab = ['num-buffers=1', '!', 'videoconvert', '!', 'pngenc', '!', 'filesink', f'location={frame}']
        subprocess.run(['gst-launch-1.0', '-q'] + src + grab, check=True)
        im = np.asarray(Image.open(frame).convert('RGB'))
        h, w = im.shape[:2]
        white = (im == 255).all(axis=2)                  # the 3D view: white background
        rows = np.where(white[:, 40])[0]
        cols = np.where(white[rows[len(rows) // 2]])[0]
        y0, y1, x0, x1 = rows.min(), rows.max() + 1, cols.min(), cols.max() + 1
        y1 -= (y1 - y0) % 2                              # encoders want even sizes
        x1 -= (x1 - x0) % 2
        print(f'recording {x1 - x0} x {y1 - y0} px at {args.fps} fps to {out}', flush=True)

        out.parent.mkdir(parents=True, exist_ok=True)
        # VP8 cannot be encoded in real time at this size: capture H.264 (fast), convert afterwards
        capture = tmp / 'capture.mkv' if out.suffix == '.webm' else out
        pipeline = src + ['!', f'video/x-raw,framerate={args.fps}/1',
                          '!', 'videocrop', f'left={x0}', f'top={y0}', f'right={w - x1}', f'bottom={h - y1}',
                          '!', 'videoconvert', '!', 'video/x-raw,format=I420', '!'] + H264
        mux = MUXERS[out.suffix] or 'matroskamux'
        rec = subprocess.Popen(['gst-launch-1.0', '-q', '-e'] + pipeline +
                               ['!', mux, '!', 'filesink', f'location={capture}'], start_new_session=True)
        time.sleep(0.5)
        send('play')
        t0 = time.time()
        if args.seconds:
            time.sleep(args.seconds)
        else:
            summary = wait_for(lambda: re.search(r'LOOP 1 SUMMARY.*', log()), 600, 'the end of the loop')
            time.sleep(3.5 / args.speed)                 # the loop ends at the last plant: show the arm folding
            print(summary.group(0)[:160] + ' ...', flush=True)
        print(f'recorded {time.time() - t0:.1f} s', flush=True)
    finally:
        if commander is not None:
            commander.stdin.close()
            commander.wait(timeout=10)
        if rec is not None:
            rec.send_signal(signal.SIGINT)               # -e: end of stream, the muxer finishes the file
            rec.wait(timeout=60)
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
    if out.suffix == '.webm':
        print('converting to VP8 ...', flush=True)
        subprocess.run(['gst-launch-1.0', '-q', 'filesrc', f'location={capture}', '!', 'matroskademux', '!',
                        'avdec_h264', '!', 'videoconvert', '!', 'video/x-raw,format=I420', '!'] + VP8 +
                       ['!', 'filesink', f'location={out}'], check=True)
    print(f'saved {out} ({out.stat().st_size / 1e6:.1f} MB)')


if __name__ == '__main__':
    main()
