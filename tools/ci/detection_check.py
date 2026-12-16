#!/usr/bin/env python3
"""CI check for Lab 4: launch both nodes on the demo video and verify the topics.

Checks
  * /image_raw, /image_with_detection and /raw_detection all publish
  * /raw_detection reaches min_rate Hz and its boxes match the demo video
    (2 or 3 boxes per frame, every box inside the image, positive range)
  * the annotated image has the same size as the input

Optional
  --mode face --source FILE   check face mode on your own video instead
  --record                    also open rqt_image_view and RViz2 (needs an X
                              display, e.g. xvfb-run) and save screenshots and a
                              screen video into demo/

Run from a built and sourced workspace:
    python3 tools/ci/detection_check.py
    xvfb-run -a -s "-screen 0 1600x700x24" python3 tools/ci/detection_check.py --record
"""
import argparse
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from mec356_vision.msg import BBoxArray

parser = argparse.ArgumentParser()
parser.add_argument('--mode', default='box', choices=['box', 'face'])
parser.add_argument('--source', default='')
parser.add_argument('--seconds', type=float, default=10.0)
parser.add_argument('--min-rate', type=float, default=10.0)
parser.add_argument('--record', action='store_true')
args = parser.parse_args()

DEMO = Path('demo')
procs = []


def start(cmd, log, **kw):
    p = subprocess.Popen(cmd, stdout=open(log, 'w'), stderr=subprocess.STDOUT,
                         start_new_session=True, **kw)
    procs.append(p)
    return p


def stop_all():
    for p in reversed(procs):
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.time() + 10
    for p in procs:
        try:
            p.wait(max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


class Monitor(Node):
    def __init__(self):
        super().__init__('lab4_check')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=30,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.raw, self.annotated, self.dets = [], [], []
        self.create_subscription(Image, '/image_raw', lambda m: self.raw.append(
            (time.monotonic(), m.width, m.height)), qos)
        self.create_subscription(Image, '/image_with_detection', lambda m: self.annotated.append(
            (time.monotonic(), m.width, m.height, m.encoding)), qos)
        self.create_subscription(BBoxArray, '/raw_detection', lambda m: self.dets.append(
            (time.monotonic(), m)), qos)


def rate(stamps):
    return (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0


def arrange_windows():
    """Put rqt_image_view on the left and RViz2 on the right of the screen."""
    if not shutil.which('xdotool'):
        return
    for name, x, w in (('rqt_image_view', 0, 700), ('RViz', 700, 900)):
        ids = subprocess.run(['xdotool', 'search', '--name', name], capture_output=True,
                             text=True).stdout.split()
        for wid in ids:
            subprocess.run(['xdotool', 'windowsize', wid, str(w), '700'])
            subprocess.run(['xdotool', 'windowmove', wid, str(x), '0'])


def main():
    launch = ['ros2', 'launch', 'mec356_vision', 'lab4.launch.py', f'mode:={args.mode}',
              'viewer:=none']
    if args.source:
        launch.append(f'source:={args.source}')
    if args.record:
        DEMO.mkdir(exist_ok=True)
        launch += ['record:=true', f'output_dir:={DEMO.resolve() / "frames"}',
                   f'duration_s:={args.seconds + 4}']
    start(launch, 'lab4_launch.log')

    if args.record:
        share = subprocess.run(['ros2', 'pkg', 'prefix', 'mec356_vision'], capture_output=True,
                               text=True).stdout.strip()
        start(['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/image_with_detection'],
              'rqt.log')
        start(['ros2', 'run', 'rviz2', 'rviz2', '-d',
               f'{share}/share/mec356_vision/config/lab4.rviz'], 'rviz.log')

    rclpy.init()
    mon = Monitor()
    t_end = time.monotonic() + args.seconds + (8 if args.record else 3)
    arranged = False
    grab = None
    shots = 0
    t_first = None
    while time.monotonic() < t_end:
        rclpy.spin_once(mon, timeout_sec=0.05)
        if mon.dets and t_first is None:
            t_first = time.monotonic()
        if args.record and t_first is not None:
            since = time.monotonic() - t_first
            if not arranged and since > 3:
                arrange_windows()
                arranged = True
            if grab is None and since > 5:
                screen = os.environ.get('DISPLAY', ':99')
                ffmpeg = '/usr/bin/ffmpeg' if Path('/usr/bin/ffmpeg').exists() else 'ffmpeg'
                grab = start([ffmpeg, '-loglevel', 'error', '-y', '-f', 'x11grab',
                              '-framerate', '15', '-video_size', '1600x700', '-i', screen,
                              '-t', str(args.seconds - 2), '-pix_fmt', 'yuv420p',
                              str(DEMO / 'rqt-rviz-demo.mp4')], 'ffmpeg.log')
            if since > 6 + 2.5 * shots and shots < 3:
                subprocess.run(['import', '-window', 'root',
                                str(DEMO / f'rqt-rviz-{shots}.png')], check=False)
                shots += 1

    raw_rate = rate([t for t, *_ in mon.raw])
    ann_rate = rate([t for t, *_ in mon.annotated])
    det_rate = rate([t for t, _ in mon.dets])
    if grab is not None:
        grab.wait(timeout=30)
    mon.destroy_node()
    rclpy.shutdown()
    stop_all()

    print(f'/image_raw            {len(mon.raw):4d} msgs  {raw_rate:5.1f} Hz')
    print(f'/image_with_detection {len(mon.annotated):4d} msgs  {ann_rate:5.1f} Hz')
    print(f'/raw_detection        {len(mon.dets):4d} msgs  {det_rate:5.1f} Hz')
    errors = []
    if not mon.raw or not mon.annotated or not mon.dets:
        errors.append('a topic did not publish')
    else:
        _, w, h = mon.raw[-1]
        if mon.annotated[-1][1:3] != (w, h) or mon.annotated[-1][3] != 'bgr8':
            errors.append(f'annotated image is {mon.annotated[-1][1:]}, input {w}x{h}')
        if det_rate < args.min_rate:
            errors.append(f'/raw_detection at {det_rate:.1f} Hz < {args.min_rate} Hz')
        counts = [len(m.boxes) for _, m in mon.dets]
        print(f'boxes per message: min {min(counts)}, max {max(counts)}, '
              f'frames with a detection {sum(c > 0 for c in counts)}/{len(counts)}')
        for _, m in mon.dets:
            for b in m.boxes:
                if not (0 <= b.x and 0 <= b.y and b.x + b.w <= w and b.y + b.h <= h
                        and b.w > 0 and b.h > 0 and b.pose.position.z > 0):
                    errors.append(f'bad box {b.x, b.y, b.w, b.h, b.pose.position.z}')
                    break
        if args.mode == 'box' and not args.source and not (min(counts) >= 2 and max(counts) <= 3):
            errors.append(f'demo video should give 2-3 boxes per frame, got {min(counts)}-{max(counts)}')
        if args.mode == 'face' and sum(c > 0 for c in counts) == 0:
            errors.append('no face detected in the whole run')
        sample = next((m for _, m in reversed(mon.dets) if m.boxes), None)
        if sample is not None:
            b = sample.boxes[0]
            print(f'sample /raw_detection: frame_id={sample.header.frame_id} '
                  f'box0 x={b.x:.0f} y={b.y:.0f} w={b.w:.0f} h={b.h:.0f} '
                  f'pose=({b.pose.position.x:.3f}, {b.pose.position.y:.3f}, '
                  f'{b.pose.position.z:.3f}) m')
    if errors:
        print('FAILED:\n  ' + '\n  '.join(errors))
        print(Path('lab4_launch.log').read_text()[-3000:])
        sys.exit(1)
    print('Lab 4 check passed')


try:
    main()
finally:
    stop_all()
