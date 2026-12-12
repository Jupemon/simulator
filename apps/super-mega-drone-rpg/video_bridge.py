#!/usr/bin/env python3
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

frame_lock = threading.Lock()
latest_jpeg = None
last_frame_at = 0.0


def capture_loop(port: int):
    global latest_jpeg, last_frame_at
    # H264 RTP from GstCameraSystem/video_text_overlay
    pipelines = [
        (
            f"udpsrc port={port} caps=application/x-rtp,media=video,encoding-name=H264,"
            f"payload=96,clock-rate=90000 ! rtph264depay ! h264parse ! avdec_h264 ! "
            f"videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false"
        ),
        (
            f"udpsrc port={port} ! application/x-rtp,encoding-name=H264,payload=96 ! "
            f"rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! "
            f"video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false"
        ),
        (
            f"udpsrc port={port} ! application/x-rtp,encoding-name=H264 ! "
            f"rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! appsink drop=true max-buffers=1 sync=false"
        ),
    ]
    idx = 0
    cap = cv2.VideoCapture(pipelines[idx], cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        print(f"[video_bridge] pipeline {idx} failed to open, trying fallback", flush=True)
        idx = 1
        cap = cv2.VideoCapture(pipelines[idx], cv2.CAP_GSTREAMER)
    while True:
        if not cap.isOpened():
            print(f"[video_bridge] capture not open, retrying pipeline {idx}", flush=True)
            time.sleep(1)
            idx = (idx + 1) % len(pipelines)
            cap = cv2.VideoCapture(pipelines[idx], cv2.CAP_GSTREAMER)
            continue
        ok, frame = cap.read()
        if not ok or frame is None:
            # No frame yet; keep waiting (stream may not have started). Don't spam.
            time.sleep(0.05)
            continue
        ok, jpg = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if not ok:
            continue
        with frame_lock:
            first = latest_jpeg is None
            latest_jpeg = jpg.tobytes()
            last_frame_at = time.time()
        if first:
            print(f"[video_bridge] first frame received on udp={port} size={frame.shape[1]}x{frame.shape[0]}", flush=True)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path not in ('/', '/stream', '/mjpeg'):
            self.send_response(404)
            self.end_headers()
            return
        self.send_response(200)
        self.send_header('Age', '0')
        self.send_header('Cache-Control', 'no-cache, private')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        try:
            while True:
                with frame_lock:
                    jpg = latest_jpeg
                if jpg is None:
                    time.sleep(0.05)
                    continue
                self.wfile.write(b'--frame\r\n')
                self.wfile.write(b'Content-Type: image/jpeg\r\n')
                self.wfile.write(f'Content-Length: {len(jpg)}\r\n\r\n'.encode())
                self.wfile.write(jpg)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
                time.sleep(0.05)
        except Exception:
            pass

    def log_message(self, fmt, *args):
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, required=True, help='UDP RTP H264 input port')
    ap.add_argument('--http-port', type=int, required=True, help='HTTP MJPEG output port')
    ap.add_argument('--host', default='127.0.0.1')
    args = ap.parse_args()

    t = threading.Thread(target=capture_loop, args=(args.port,), daemon=True)
    t.start()

    server = ThreadingHTTPServer((args.host, args.http_port), Handler)
    print(f'video bridge listening on http://{args.host}:{args.http_port}/stream (udp input {args.port})', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
