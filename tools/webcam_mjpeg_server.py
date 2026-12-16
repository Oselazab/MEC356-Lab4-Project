#!/usr/bin/env python3
"""Stream a Windows webcam to ROS 2 in WSL as MJPEG over HTTP.

WSL 2 does not see USB webcams without usbipd, so run this on Windows and
point image_publisher at the stream instead:

  Windows (PowerShell):  pip install opencv-python
                         python tools\\webcam_mjpeg_server.py --camera 0 --port 8080
  WSL:                   ros2 launch mec356_vision lab4.launch.py mode:=face \\
                             source:=http://<windows-host>:8080/stream.mjpg

<windows-host> is localhost with WSL mirrored networking, otherwise the
address printed by:  ip route show default | awk '{print $3}'
Allow Python through the Windows firewall on private networks when asked.

--source also accepts a video file, which is handy to test the stream without
a camera. Stop with Ctrl+C. Disconnecting the camera makes the server retry
every second instead of exiting.
"""
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

BOUNDARY = b'frame'


class Grabber(threading.Thread):
    """Reads frames in the background; HTTP clients get the latest JPEG."""

    def __init__(self, source, width, height, quality):
        super().__init__(daemon=True)
        self.source, self.size, self.quality = source, (width, height), quality
        self.jpeg = None
        self.seq = 0
        self.cond = threading.Condition()
        self.running = True

    def open(self):
        if isinstance(self.source, int):
            cap = cv2.VideoCapture(self.source, cv2.CAP_DSHOW) if hasattr(cv2, 'CAP_DSHOW') \
                else cv2.VideoCapture(self.source)
            if not cap.isOpened():
                cap = cv2.VideoCapture(self.source)
            if self.size[0] > 0:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        else:
            cap = cv2.VideoCapture(self.source)
        return cap if cap.isOpened() else None

    def run(self):
        cap, period = None, 1.0 / 30
        while self.running:
            if cap is None:
                cap = self.open()
                if cap is None:
                    print(f'cannot open {self.source!r}, retrying in 1 s')
                    time.sleep(1.0)
                    continue
                fps = cap.get(cv2.CAP_PROP_FPS)
                period = 1.0 / fps if 1 <= fps <= 120 else 1.0 / 30
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok:
                if not isinstance(self.source, int):     # video file: loop
                    cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                print('camera read failed, reopening')
                cap.release()
                cap = None
                continue
            ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if ok:
                with self.cond:
                    self.jpeg, self.seq = buf.tobytes(), self.seq + 1
                    self.cond.notify_all()
            if not isinstance(self.source, int):        # pace files at their own rate
                time.sleep(max(0.0, period - (time.monotonic() - t0)))


def make_handler(grabber):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path not in ('/', '/stream.mjpg'):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type',
                             f'multipart/x-mixed-replace; boundary={BOUNDARY.decode()}')
            self.send_header('Cache-Control', 'no-cache')
            self.end_headers()
            last = -1
            try:
                while True:
                    with grabber.cond:
                        grabber.cond.wait_for(lambda: grabber.seq != last, timeout=2.0)
                        jpeg, last = grabber.jpeg, grabber.seq
                    if jpeg is None:
                        continue
                    self.wfile.write(b'--' + BOUNDARY + b'\r\nContent-Type: image/jpeg\r\n'
                                     + f'Content-Length: {len(jpeg)}\r\n\r\n'.encode()
                                     + jpeg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, fmt, *args):
            print(f'{self.client_address[0]} {fmt % args}')
    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--camera', type=int, default=0, help='camera index (default 0)')
    ap.add_argument('--source', default='', help='video file instead of a camera')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--quality', type=int, default=85)
    args = ap.parse_args()
    grabber = Grabber(args.source or args.camera, args.width, args.height, args.quality)
    grabber.start()
    server = ThreadingHTTPServer((args.bind, args.port), make_handler(grabber))
    server.daemon_threads = True
    print(f'Streaming {args.source or f"camera {args.camera}"} on '
          f'http://{args.bind}:{args.port}/stream.mjpg  (Ctrl+C to stop)')
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        grabber.running = False
        server.server_close()


if __name__ == '__main__':
    main()
