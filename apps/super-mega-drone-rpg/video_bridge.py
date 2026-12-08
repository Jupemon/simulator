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
    pipeline = (
        f"udpsrc port={port} caps=application/x-rtp,media=video,encoding-name=H264,"
        f"payload=96,clock-rate=90000 ! rtph264depay ! avdec_h264 ! videoconvert ! "
        f"video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false"
    )
    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
    if not cap.isOpened():
        # fallback: try without explicit caps
        pipeline2 = (
            f"udpsrc port={port} ! application/x-rtp,encoding-name=H264,payload=96 ! "
            f"rtph264depay ! avdec_h264 ! videoconvert ! appsink drop=true max-buffers=1 sync=false"
        )
        cap = cv2.VideoCapture(pipeline2, cv2.CAP_GSTREAMER)
    while True:
        if not cap.isOpened():
            time.sleep(1)
            cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
            continue
        ok, frame = cap.read()
        if not ok or frame is None:
            time.sleep(0.05)
            continue
        ok, jpg = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if not ok:
            continue
        with frame_lock:
            latest_jpeg = jpg.tobytes()
            last_frame_at = time.time()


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
