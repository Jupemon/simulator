#!/usr/bin/env python3
"""Video text overlay: receives RTP/H.264 from Gazebo, draws port text, re-streams to QGC."""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
import threading
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import gi
import numpy as np

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E422

LOG = logging.getLogger("videotextoverlay")


@dataclass
class Settings:
    input_port: int
    output_host: str
    output_port: int
    extra_output_host: str
    extra_output_port: int
    port_number: int
    status_port: int


class OverlayStatus:
    def __init__(self):
        self._lock = threading.Lock()
        self._text = ""

    def set(self, text: str) -> None:
        with self._lock:
            self._text = text

    def get(self) -> str:
        with self._lock:
            return self._text


class Overlay:
    def __init__(self, port_number: int, status: OverlayStatus):
        self.port_number = port_number
        self.status = status

    def apply(self, frame: np.ndarray, frame_number: int) -> np.ndarray:
        h, w = frame.shape[:2]

        # Draw port number banner at top
        banner_text = f"VIDEO PORT {self.port_number}"
        cv2.rectangle(frame, (0, 0), (w, 40), (0, 0, 0), -1)
        cv2.putText(
            frame, banner_text, (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA,
        )

        # Draw status text (e.g. crash countdown) below banner
        status_text = self.status.get()
        if status_text:
            cv2.rectangle(frame, (0, 40), (w, 70), (0, 0, 150), -1)
            cv2.putText(
                frame, status_text, (10, 66),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA,
            )

        # Center reticle
        center = (w // 2, h // 2)
        cv2.drawMarker(frame, center, (0, 220, 255), cv2.MARKER_CROSS, 24, 2)

        # Frame counter
        cv2.putText(
            frame, f"FRAME {frame_number}", (16, h - 18),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1, cv2.LINE_AA,
        )
        return frame


def parse_args() -> Settings:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-port", type=int, default=5600,
                        help="UDP port receiving RTP/H.264 from Gazebo")
    parser.add_argument("--output-host", default="127.0.0.1",
                        help="Primary output host (QGroundControl / receiver)")
    parser.add_argument("--output-port", type=int, default=5600,
                        help="UDP port for RTP/H.264 output to primary host")
    parser.add_argument("--extra-output-host", default="",
                        help="Optional extra output host (e.g. SMDR)")
    parser.add_argument("--extra-output-port", type=int, default=0,
                        help="Optional extra UDP port for RTP/H.264 output")
    parser.add_argument("--port-number", type=int, default=5600,
                        help="Port number to display as overlay text")
    parser.add_argument("--status-port", type=int, default=8762,
                        help="Local HTTP port for live status text (crash countdown)")
    args = parser.parse_args()
    for name in ("input_port", "output_port", "status_port"):
        if not 1 <= getattr(args, name) <= 65535:
            parser.error(f"--{name.replace('_', '-')} must be between 1 and 65535")
    if args.extra_output_port and not 1 <= args.extra_output_port <= 65535:
        parser.error("--extra-output-port must be between 1 and 65535")
    return Settings(args.input_port, args.output_host, args.output_port,
                    args.extra_output_host, args.extra_output_port,
                    args.port_number, args.status_port)


def make_status_server(port: int, status: OverlayStatus) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            if self.path != "/status":
                self.send_error(404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 <= length <= 4096:
                    raise ValueError("invalid request size")
                payload = json.loads(self.rfile.read(length).decode("utf-8"))
                text = payload.get("text", "")
                if not isinstance(text, str):
                    raise ValueError("text must be a string")
                status.set(text[:120])
            except (ValueError, json.JSONDecodeError) as exc:
                self.send_error(400, str(exc))
                return
            self.send_response(204)
            self.end_headers()

        def log_message(self, _format, *_args):
            return

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name="overlay-status-api", daemon=True).start()
    return server


def make_input_pipeline(port: int) -> Gst.Pipeline:
    description = (
        f"udpsrc port={port} buffer-size=2097152 "
        "caps=\"application/x-rtp,media=(string)video,encoding-name=(string)H264,"
        "payload=(int)96,clock-rate=(int)90000\" ! "
        "rtpjitterbuffer latency=50 drop-on-latency=true ! rtph264depay ! "
        "h264parse ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! "
        "appsink name=frames emit-signals=false max-buffers=2 drop=true sync=false"
    )
    pipeline = Gst.parse_launch(description)
    if not isinstance(pipeline, Gst.Pipeline):
        raise RuntimeError("Could not create input GStreamer pipeline")
    return pipeline


def make_output_pipeline(width: int, height: int, fps_n: int, fps_d: int,
                         host: str, port: int,
                         extra_host: str = "", extra_port: int = 0) -> tuple[Gst.Pipeline, Gst.Element]:
    sink = f"udpsink host={host} port={port} sync=false async=false"
    if extra_host and extra_port:
        sink += f" t. ! queue ! udpsink host={extra_host} port={extra_port} sync=false async=false"
        description = (
            f"appsrc name=framesrc is-live=true block=true format=time do-timestamp=true "
            f"caps=video/x-raw,format=BGR,width={width},height={height},framerate={fps_n}/{fps_d} ! "
            "queue leaky=downstream max-size-buffers=2 ! videoconvert ! "
            f"x264enc tune=zerolatency speed-preset=ultrafast key-int-max=30 ! "
            "h264parse config-interval=-1 ! rtph264pay pt=96 config-interval=1 ! tee name=t "
            f"t. ! queue ! {sink.split(' t. ! queue ! ',1)[0]}"
        )
        # rebuild cleanly
        description = (
            f"appsrc name=framesrc is-live=true block=true format=time do-timestamp=true "
            f"caps=video/x-raw,format=BGR,width={width},height={height},framerate={fps_n}/{fps_d} ! "
            "queue leaky=downstream max-size-buffers=2 ! videoconvert ! "
            f"x264enc tune=zerolatency speed-preset=ultrafast key-int-max=30 ! "
            "h264parse config-interval=-1 ! rtph264pay pt=96 config-interval=1 ! tee name=t "
            f"t. ! queue ! udpsink host={host} port={port} sync=false async=false "
            f"t. ! queue ! udpsink host={extra_host} port={extra_port} sync=false async=false"
        )
    else:
        description = (
            f"appsrc name=framesrc is-live=true block=true format=time do-timestamp=true "
            f"caps=video/x-raw,format=BGR,width={width},height={height},framerate={fps_n}/{fps_d} ! "
            "queue leaky=downstream max-size-buffers=2 ! videoconvert ! "
            f"x264enc tune=zerolatency speed-preset=ultrafast key-int-max=30 ! "
            "h264parse config-interval=-1 ! rtph264pay pt=96 config-interval=1 ! "
            f"udpsink host={host} port={port} sync=false async=false"
        )
    pipeline = Gst.parse_launch(description)
    source = pipeline.get_by_name("framesrc")
    if source is None:
        raise RuntimeError("Could not create output appsrc")
    return pipeline, source


def check_bus(pipeline: Gst.Pipeline, label: str) -> None:
    message = pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
    if message:
        error, debug = message.parse_error()
        raise RuntimeError(f"{label} GStreamer error: {error.message} ({debug or 'no details'})")


def run(settings: Settings) -> int:
    Gst.init(None)
    status = OverlayStatus()
    status_server = make_status_server(settings.status_port, status)
    overlay = Overlay(settings.port_number, status)
    input_pipeline = make_input_pipeline(settings.input_port)
    sink = input_pipeline.get_by_name("frames")
    output_pipeline = None
    source = None
    running = True

    def stop(_signum, _frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    input_pipeline.set_state(Gst.State.PLAYING)
    LOG.info("Listening for Gazebo RTP/H.264 on UDP %d", settings.input_port)
    LOG.info("Sending processed RTP/H.264 to %s:%d", settings.output_host, settings.output_port)
    if settings.extra_output_host and settings.extra_output_port:
        LOG.info("Also sending processed RTP/H.264 to %s:%d", settings.extra_output_host, settings.extra_output_port)

    frame_number = 0
    last_log = 0
    import time
    last_log = time.monotonic()
    try:
        while running:
            sample = sink.emit("try-pull-sample", 200 * Gst.MSECOND)
            if sample is None:
                check_bus(input_pipeline, "input")
                if output_pipeline:
                    check_bus(output_pipeline, "output")
                continue

            caps = sample.get_caps()
            structure = caps.get_structure(0)
            width = structure.get_value("width")
            height = structure.get_value("height")
            try:
                has_fps, fps_n, fps_d = structure.get_fraction("framerate")
            except (TypeError, ValueError):
                has_fps, fps_n, fps_d = False, 30, 1
            if not has_fps or fps_d == 0:
                fps_n, fps_d = 30, 1

            buffer = sample.get_buffer()
            ok, mapped = buffer.map(Gst.MapFlags.READ)
            if not ok:
                LOG.warning("Could not map decoded frame; skipping")
                continue
            try:
                row_stride = mapped.size // height
                if row_stride < width * 3:
                    raise RuntimeError("Decoded BGR frame is smaller than caps dimensions")
                rows = np.frombuffer(mapped.data, dtype=np.uint8).reshape(height, row_stride)
                frame = rows[:, :width * 3].reshape(height, width, 3).copy()
            finally:
                buffer.unmap(mapped)

            if output_pipeline is None:
                output_pipeline, source = make_output_pipeline(
                    width, height, fps_n, fps_d, settings.output_host,
                    settings.output_port, settings.extra_output_host, settings.extra_output_port)
                output_pipeline.set_state(Gst.State.PLAYING)
                LOG.info("Video format: %dx%d at %d/%d fps", width, height, fps_n, fps_d)

            frame_number += 1
            frame = overlay.apply(frame, frame_number)
            out = Gst.Buffer.new_allocate(None, frame.nbytes, None)
            out.fill(0, frame.tobytes())
            result = source.emit("push-buffer", out)
            if result != Gst.FlowReturn.OK:
                check_bus(output_pipeline, "output")
                if result not in (Gst.FlowReturn.FLUSHING, Gst.FlowReturn.EOS):
                    raise RuntimeError(f"Output appsrc rejected frame: {result.value_nick}")
            now = time.monotonic()
            if now - last_log >= 5:
                LOG.info("Processed %d frames", frame_number)
                last_log = now
    finally:
        status_server.shutdown()
        status_server.server_close()
        if source is not None:
            source.emit("end-of-stream")
        if output_pipeline:
            output_pipeline.set_state(Gst.State.NULL)
        input_pipeline.set_state(Gst.State.NULL)
    LOG.info("Stopped after %d frames", frame_number)
    return 0


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        return run(parse_args())
    except (RuntimeError, ValueError, OSError) as exc:
        LOG.error("%s", exc)
        return 1


if __name__ == "__main__":
    sys.exit(main())
