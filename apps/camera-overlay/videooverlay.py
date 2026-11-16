#!/usr/bin/env python3
"""Bridge an RTP/H.264 camera stream through OpenCV and back to RTP/H.264."""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
import threading
import time
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import gi
import numpy as np

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402

LOG = logging.getLogger("videooverlay")


@dataclass
class Settings:
    input_port: int
    output_host: str
    output_port: int
    text: str
    cascade: str | None
    bitrate: int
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
    def __init__(self, text: str, cascade_path: str | None, status: OverlayStatus):
        self.text = text
        self.status = status
        self.detector = None
        if cascade_path:
            detector = cv2.CascadeClassifier(cascade_path)
            if detector.empty():
                raise ValueError(f"Could not load cascade classifier: {cascade_path}")
            self.detector = detector

    @staticmethod
    def _wrap_text(text: str, max_width: int, scale: float, thickness: int) -> list[str]:
        """Wrap overlay text to the available pixel width, including long words."""
        if max_width <= 1:
            return [""]
        words = text.split()
        lines: list[str] = []
        current = ""
        for word in words or [text]:
            candidate = f"{current} {word}".strip()
            width = cv2.getTextSize(candidate, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0]
            if width <= max_width:
                current = candidate
                continue
            if current:
                lines.append(current)
                current = ""
            # Split an unbroken token (for example a URL) at character boundaries.
            for char in word:
                candidate = current + char
                width = cv2.getTextSize(candidate, cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][0]
                if current and width > max_width:
                    lines.append(current)
                    current = char
                else:
                    current = candidate
        if current:
            lines.append(current)
        return lines

    @classmethod
    def _draw_banner(cls, frame: np.ndarray, text: str, y: int, color: tuple[int, int, int],
                     max_bottom: int, preferred_scale: float, text_color: tuple[int, int, int],
                     thickness: int = 2) -> int:
        """Draw a wrapped banner and return the next available y coordinate."""
        h, w = frame.shape[:2]
        pad_x, pad_y = min(12, max(1, w // 30)), 5
        available_width = max(1, w - 2 * pad_x - 2 * pad_x)
        # Choose a size that lets the wrapped lines fit vertically as well.
        for scale in (preferred_scale, 0.6, 0.5, 0.4, 0.3, 0.22):
            lines = cls._wrap_text(text, available_width, scale, thickness)
            line_height = cv2.getTextSize("Ag", cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)[0][1] + 4
            if y + 2 * pad_y + len(lines) * line_height <= max_bottom or scale == 0.22:
                break
        banner_height = min(max(1, h - y), 2 * pad_y + len(lines) * line_height)
        if banner_height <= 0:
            return y
        cv2.rectangle(frame, (0, y), (w - 1, min(h - 1, y + banner_height)), color, -1)
        baseline_y = y + pad_y + line_height - 4
        for line in lines:
            if baseline_y >= min(h, y + banner_height):
                break
            cv2.putText(frame, line, (pad_x, baseline_y), cv2.FONT_HERSHEY_SIMPLEX,
                        scale, text_color, thickness, cv2.LINE_AA)
            baseline_y += line_height
        return y + banner_height + 4

    def apply(self, frame: np.ndarray, frame_number: int) -> np.ndarray:
        h, w = frame.shape[:2]
        next_y = self._draw_banner(frame, self.text, 8, (15, 20, 24),
                                   max(8, h // 3), 0.68, (90, 235, 120))

        status_text = self.status.get()
        if status_text:
            # Make contact alerts visibly distinct from the standard status
            # and countdown banners while keeping all text readable.
            background = (0, 115, 220) if status_text.startswith("COLLISION") else (20, 20, 180)
            next_y = self._draw_banner(frame, status_text, next_y, background,
                                       max(next_y, h // 2), 0.7, (255, 255, 255))

        # A clear center reticle and direction arrow make it easy to confirm
        # the processed stream is reaching QGroundControl.
        center = (w // 2, h // 2)
        cv2.drawMarker(frame, center, (0, 220, 255), cv2.MARKER_CROSS, 24, 2)
        cv2.arrowedLine(frame, (center[0], min(h - 20, center[1] + 100)),
                        (center[0], min(h - 20, center[1] + 25)),
                        (0, 220, 255), 2, tipLength=0.25)

        if self.detector:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            for x, y, box_w, box_h in self.detector.detectMultiScale(
                    gray, scaleFactor=1.1, minNeighbors=4, minSize=(24, 24)):
                cv2.rectangle(frame, (x, y), (x + box_w, y + box_h), (30, 80, 255), 2)
                cv2.putText(frame, "object", (x, max(20, y - 7)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (30, 80, 255), 2, cv2.LINE_AA)

        cv2.putText(frame, f"FRAME {frame_number}", (16, h - 18),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (240, 240, 240), 1, cv2.LINE_AA)
        return frame


def parse_args() -> Settings:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-port", type=int, default=5600,
                        help="UDP port receiving RTP/H.264 from Gazebo (default: 5600)")
    parser.add_argument("--output-host", default="127.0.0.1",
                        help="QGroundControl host or multicast address (default: 127.0.0.1)")
    parser.add_argument("--output-port", type=int, default=5601,
                        help="UDP port for RTP/H.264 output (default: 5601)")
    parser.add_argument("--text", default="GAZEBO CAMERA | VIDEO OVERLAY",
                        help="Text shown at the top of every frame")
    parser.add_argument("--cascade", help="Optional OpenCV Haar cascade XML for basic object boxes")
    parser.add_argument("--bitrate", type=int, default=2500,
                        help="Output encoder bitrate in kbit/s (default: 2500)")
    parser.add_argument("--status-port", type=int, default=8762,
                        help="Local HTTP port for live status text from the GM app (default: 8762)")
    args = parser.parse_args()
    for name in ("input_port", "output_port"):
        if not 1 <= getattr(args, name) <= 65535:
            parser.error(f"--{name.replace('_', '-')} must be between 1 and 65535")
    if args.bitrate < 1:
        parser.error("--bitrate must be positive")
    if not 1 <= args.status_port <= 65535:
        parser.error("--status-port must be between 1 and 65535")
    return Settings(args.input_port, args.output_host, args.output_port,
                    args.text, args.cascade, args.bitrate, args.status_port)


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
            except (ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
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
                         host: str, port: int, bitrate: int) -> tuple[Gst.Pipeline, Gst.Element]:
    description = (
        f"appsrc name=framesrc is-live=true block=true format=time do-timestamp=true "
        f"caps=video/x-raw,format=BGR,width={width},height={height},framerate={fps_n}/{fps_d} ! "
        "queue leaky=downstream max-size-buffers=2 ! videoconvert ! "
        f"x264enc tune=zerolatency speed-preset=ultrafast bitrate={bitrate} key-int-max=30 ! "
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
    overlay = Overlay(settings.text, settings.cascade, status)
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

    frame_number = 0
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
            width, height = structure.get_value("width"), structure.get_value("height")
            try:
                has_fps, fps_n, fps_d = structure.get_fraction("framerate")
            except (TypeError, ValueError):
                has_fps, fps_n, fps_d = False, 30, 1
            if not has_fps or fps_d == 0:
                # Caps may omit framerate or expose an unusable value.
                fps_n, fps_d = 30, 1
            buffer = sample.get_buffer()
            ok, mapped = buffer.map(Gst.MapFlags.READ)
            if not ok:
                LOG.warning("Could not map decoded frame; skipping")
                continue
            try:
                # GStreamer may pad each BGR row to an aligned byte stride,
                # especially for odd frame widths.
                row_stride = mapped.size // height
                if row_stride < width * 3:
                    raise RuntimeError("Decoded BGR frame is smaller than its caps dimensions")
                rows = np.frombuffer(mapped.data, dtype=np.uint8).reshape(height, row_stride)
                frame = rows[:, :width * 3].reshape(height, width, 3).copy()
            finally:
                buffer.unmap(mapped)

            if output_pipeline is None:
                output_pipeline, source = make_output_pipeline(
                    width, height, fps_n, fps_d, settings.output_host,
                    settings.output_port, settings.bitrate)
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
