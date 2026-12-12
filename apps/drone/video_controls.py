#!/usr/bin/env python3
"""MAVLink camera component for a drone container.

Runs alongside PX4 and advertises a video stream to QGC so the ground station
can identify which camera feed belongs to which drone.

For now this component only announces stream metadata. Future versions can
handle camera control commands (gimbal, zoom, etc.) via Gazebo.
"""

from __future__ import annotations

import argparse
import logging
import os
import select
import socket
import struct
import time

LOG = logging.getLogger("video_controls")

# MAVLink v2 constants
STX_V2 = 0xFD

# Message IDs
MAV_MSG_HEARTBEAT = 0
MAV_MSG_COMMAND_LONG = 76
MAV_MSG_COMMAND_ACK = 77
MAV_MSG_CAMERA_INFORMATION = 259
MAV_MSG_VIDEO_STREAM_INFORMATION = 269
MAV_MSG_VIDEO_STREAM_STATUS = 270

# CRC_EXTRA values for MAVLink common messages we use
CRC_EXTRA = {
    MAV_MSG_HEARTBEAT: 50,
    MAV_MSG_COMMAND_LONG: 152,
    MAV_MSG_COMMAND_ACK: 143,
    MAV_MSG_CAMERA_INFORMATION: 92,
    MAV_MSG_VIDEO_STREAM_INFORMATION: 109,
    MAV_MSG_VIDEO_STREAM_STATUS: 59,
}

# MAVLink enums
MAV_TYPE_CAMERA = 30
MAV_AUTOPILOT_INVALID = 8
MAV_STATE_ACTIVE = 4
MAV_COMP_ID_CAMERA = 100

MAV_CMD_REQUEST_MESSAGE = 512
MAV_CMD_REQUEST_CAMERA_INFORMATION = 521
MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION = 2504
MAV_CMD_REQUEST_VIDEO_STREAM_STATUS = 2505

MAV_RESULT_ACCEPTED = 0
MAV_RESULT_UNSUPPORTED = 3

VIDEO_STREAM_TYPE_RTPUDP = 0
VIDEO_STREAM_STATUS_FLAGS_RUNNING = 1
CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM = 0x0001


def x25_crc_accumulate(byte: int, crc: int) -> int:
    tmp = byte ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    crc = (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    return crc & 0xFFFF


def x25_crc(data: bytes, crc_extra: int | None = None) -> int:
    crc = 0xFFFF
    for b in data:
        crc = x25_crc_accumulate(b, crc)
    if crc_extra is not None:
        crc = x25_crc_accumulate(crc_extra & 0xFF, crc)
    return crc


def encode_frame(msg_id: int, payload: bytes, sys_id: int, comp_id: int, seq: int) -> bytes:
    crc_extra = CRC_EXTRA.get(msg_id)
    header = struct.pack(
        "<BBBBBBBHB",
        STX_V2,
        len(payload),
        0,  # incompat flags
        0,  # compat flags
        seq & 0xFF,
        sys_id & 0xFF,
        comp_id & 0xFF,
        msg_id & 0xFFFF,
        (msg_id >> 16) & 0xFF,
    )
    # CRC is over bytes after STX through payload, plus CRC_EXTRA
    crc = x25_crc(header[1:] + payload, crc_extra)
    return header + payload + struct.pack("<H", crc)


def decode_frames(buf: bytes) -> list[dict]:
    frames: list[dict] = []
    i = 0
    while i < len(buf):
        if buf[i] != STX_V2:
            i += 1
            continue
        if i + 12 > len(buf):
            break
        payload_len = buf[i + 1]
        frame_len = 10 + payload_len + 2
        if i + frame_len > len(buf):
            break
        frame = buf[i : i + frame_len]
        seq = frame[4]
        sys_id = frame[5]
        comp_id = frame[6]
        msg_id = frame[7] | (frame[8] << 8) | (frame[9] << 16)
        payload = frame[10 : 10 + payload_len]
        rx_crc = struct.unpack_from("<H", frame, 10 + payload_len)[0]
        crc_extra = CRC_EXTRA.get(msg_id)
        calc_crc = x25_crc(frame[1 : 10 + payload_len], crc_extra)
        if calc_crc == rx_crc:
            frames.append(
                {
                    "seq": seq,
                    "sys_id": sys_id,
                    "comp_id": comp_id,
                    "msg_id": msg_id,
                    "payload": payload,
                }
            )
            i += frame_len
        else:
            i += 1
    return frames


def build_heartbeat() -> bytes:
    # HEARTBEAT: custom_mode(u32), type(u8), autopilot(u8), base_mode(u8),
    # system_status(u8), mavlink_version(u8)
    return struct.pack("<IBBBBB", 0, MAV_TYPE_CAMERA, MAV_AUTOPILOT_INVALID, 0, MAV_STATE_ACTIVE, 3)


def build_command_ack(command: int, result: int) -> bytes:
    # COMMAND_ACK: command(u16), result(u8), progress(u8), result_param2(i32),
    # target_system(u8), target_component(u8)
    return struct.pack("<HBBiBB", command & 0xFFFF, result & 0xFF, 0, 0, 0, 0)


def pack_char_array(text: str, length: int) -> bytes:
    raw = text.encode("utf-8", errors="ignore")[:length]
    return raw + b"\x00" * (length - len(raw))


def build_camera_information() -> bytes:
    # CAMERA_INFORMATION (259)
    # Wire order: time_boot_ms(u32), firmware_version(u32), focal_length(f),
    # sensor_size_h(f), sensor_size_v(f), flags(u32), resolution_h(u16),
    # resolution_v(u16), cam_definition_version(u16), vendor_name[32],
    # model_name[32], lens_id(u8), cam_definition_uri[140]
    vendor = pack_char_array("Simulator", 32)
    model = pack_char_array("GazeboCamera", 32)
    cam_def_uri = pack_char_array("", 140)
    return struct.pack(
        "<IIfffIHHH32s32sB140s",
        0,  # time_boot_ms
        1,  # firmware_version
        0.0,  # focal_length
        0.0,  # sensor_size_h
        0.0,  # sensor_size_v
        CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM,
        0,  # resolution_h (unknown)
        0,  # resolution_v (unknown)
        0,  # cam_definition_version
        vendor,
        model,
        0,  # lens_id
        cam_def_uri,
    )


def build_video_stream_information(stream_name: str, stream_uri: str) -> bytes:
    # VIDEO_STREAM_INFORMATION (269)
    # Wire order: framerate(f), bitrate(u32), flags(u16), resolution_h(u16),
    # resolution_v(u16), rotation(u16), hfov(u16), stream_id(u8), count(u8),
    # type(u8), name[32], uri[160]
    name = pack_char_array(stream_name, 32)
    uri = pack_char_array(stream_uri, 160)
    return struct.pack(
        "<fIHHHHHBBB32s160s",
        0.0,  # framerate (unknown)
        0,  # bitrate
        VIDEO_STREAM_STATUS_FLAGS_RUNNING,
        0,  # resolution_h
        0,  # resolution_v
        0,  # rotation
        0,  # hfov
        1,  # stream_id
        1,  # count
        VIDEO_STREAM_TYPE_RTPUDP,
        name,
        uri,
    )


def build_video_stream_status() -> bytes:
    # VIDEO_STREAM_STATUS (270)
    # Wire order: framerate(f), bitrate(u32), flags(u16), resolution_h(u16),
    # resolution_v(u16), rotation(u16), hfov(u16), stream_id(u8)
    return struct.pack(
        "<fIHHHHHB",
        0.0,  # framerate
        0,  # bitrate
        VIDEO_STREAM_STATUS_FLAGS_RUNNING,
        0,  # resolution_h
        0,  # resolution_v
        0,  # rotation
        0,  # hfov
        1,  # stream_id
    )


class VideoControls:
    def __init__(
        self,
        sys_id: int,
        comp_id: int,
        qgc_host: str,
        qgc_port: int,
        stream_name: str,
        stream_uri: str,
        extra_host: str | None = None,
        extra_port: int | None = None,
    ):
        self.sys_id = sys_id
        self.comp_id = comp_id
        self.qgc_host = qgc_host
        self.qgc_port = qgc_port
        self.extra_host = extra_host
        self.extra_port = extra_port
        self.stream_name = stream_name
        self.stream_uri = stream_uri
        self.seq = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        # Bind to ephemeral port to receive responses/commands from QGC
        self.sock.bind(("0.0.0.0", 0))

    def _destinations(self) -> list[tuple[str, int]]:
        dests: list[tuple[str, int]] = [(self.qgc_host, self.qgc_port)]
        if self.extra_host and self.extra_port:
            extra = (self.extra_host, int(self.extra_port))
            if extra not in dests:
                dests.append(extra)
        return dests

    def _next_seq(self) -> int:
        s = self.seq
        self.seq = (self.seq + 1) & 0xFF
        return s

    def send(self, msg_id: int, payload: bytes) -> None:
        frame = encode_frame(msg_id, payload, self.sys_id, self.comp_id, self._next_seq())
        for host, port in self._destinations():
            try:
                self.sock.sendto(frame, (host, port))
            except OSError as exc:
                LOG.warning("Failed to send MAVLink msg %d to %s:%s: %s", msg_id, host, port, exc)

    def send_heartbeat(self) -> None:
        self.send(MAV_MSG_HEARTBEAT, build_heartbeat())

    def send_camera_information(self) -> None:
        self.send(MAV_MSG_CAMERA_INFORMATION, build_camera_information())
        LOG.info("Sent CAMERA_INFORMATION for sysid=%d compid=%d", self.sys_id, self.comp_id)

    def send_video_stream_information(self) -> None:
        self.send(
            MAV_MSG_VIDEO_STREAM_INFORMATION,
            build_video_stream_information(self.stream_name, self.stream_uri),
        )
        LOG.info(
            "Sent VIDEO_STREAM_INFORMATION: name=%r uri=%r sysid=%d compid=%d",
            self.stream_name,
            self.stream_uri,
            self.sys_id,
            self.comp_id,
        )

    def send_video_stream_status(self) -> None:
        self.send(MAV_MSG_VIDEO_STREAM_STATUS, build_video_stream_status())

    def handle_command_long(self, payload: bytes) -> None:
        if len(payload) < 33:
            return
        # COMMAND_LONG wire order: param1..param7(f), command(u16), target_system(u8),
        # target_component(u8), confirmation(u8)
        params = struct.unpack_from("<7f", payload, 0)
        command = struct.unpack_from("<H", payload, 28)[0]
        target_system = payload[30]
        target_component = payload[31]

        # Only respond if addressed to us or broadcast to our system
        if target_system not in (0, self.sys_id):
            return
        if target_component not in (0, self.comp_id, MAV_COMP_ID_CAMERA):
            return

        LOG.info(
            "Received COMMAND_LONG cmd=%d target=%d/%d params=%s",
            command,
            target_system,
            target_component,
            params,
        )

        if command == MAV_CMD_REQUEST_MESSAGE:
            requested_msg = int(params[0])
            self._handle_request_message(requested_msg, command)
        elif command == MAV_CMD_REQUEST_CAMERA_INFORMATION:
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_ACCEPTED))
            self.send_camera_information()
        elif command == MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION:
            stream_id = int(params[0])
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_ACCEPTED))
            if stream_id in (0, 1):
                self.send_video_stream_information()
        elif command == MAV_CMD_REQUEST_VIDEO_STREAM_STATUS:
            stream_id = int(params[0])
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_ACCEPTED))
            if stream_id in (0, 1):
                self.send_video_stream_status()
        else:
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_UNSUPPORTED))

    def _handle_request_message(self, requested_msg: int, command: int) -> None:
        if requested_msg == MAV_MSG_CAMERA_INFORMATION:
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_ACCEPTED))
            self.send_camera_information()
        elif requested_msg == MAV_MSG_VIDEO_STREAM_INFORMATION:
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_ACCEPTED))
            self.send_video_stream_information()
        elif requested_msg == MAV_MSG_VIDEO_STREAM_STATUS:
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_ACCEPTED))
            self.send_video_stream_status()
        else:
            self.send(MAV_MSG_COMMAND_ACK, build_command_ack(command, MAV_RESULT_UNSUPPORTED))
            LOG.debug("Unsupported REQUEST_MESSAGE msg_id=%d", requested_msg)

    def handle_frame(self, frame: dict) -> None:
        if frame["msg_id"] == MAV_MSG_COMMAND_LONG:
            self.handle_command_long(frame["payload"])

    def run(self) -> None:
        LOG.info(
            "Starting video_controls: sysid=%d compid=%d qgc=%s:%d extra=%s stream=%r uri=%r",
            self.sys_id,
            self.comp_id,
            self.qgc_host,
            self.qgc_port,
            f"{self.extra_host}:{self.extra_port}" if self.extra_host and self.extra_port else "(disabled)",
            self.stream_name,
            self.stream_uri,
        )
        last_heartbeat = 0.0
        last_stream_info = 0.0
        while True:
            now = time.monotonic()
            if now - last_heartbeat >= 1.0:
                self.send_heartbeat()
                last_heartbeat = now
            if now - last_stream_info >= 5.0:
                # Proactively advertise stream so QGC can discover/refresh it
                # without waiting for a request.
                self.send_camera_information()
                self.send_video_stream_information()
                self.send_video_stream_status()
                last_stream_info = now

            readable, _, _ = select.select([self.sock], [], [], 0.2)
            if not readable:
                continue
            try:
                data, _addr = self.sock.recvfrom(4096)
            except OSError as exc:
                LOG.warning("recv error: %s", exc)
                continue
            for frame in decode_frames(data):
                try:
                    self.handle_frame(frame)
                except Exception:
                    LOG.exception("Error handling MAVLink frame msg_id=%s", frame.get("msg_id"))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sys-id", type=int, required=True, help="MAVLink system ID (same as PX4 MAV_SYS_ID)")
    parser.add_argument("--comp-id", type=int, default=MAV_COMP_ID_CAMERA, help="MAVLink component ID")
    parser.add_argument("--qgc-host", default="127.0.0.1", help="QGC host for MAVLink telemetry")
    parser.add_argument("--qgc-port", type=int, default=14550, help="QGC MAVLink UDP port")
    parser.add_argument("--extra-host", default="", help="Optional extra MAVLink destination host (e.g. Super Mega Drone RPG). Defaults to VIDEO_CONTROLS_EXTRA_HOST env.")
    parser.add_argument("--extra-port", type=int, default=0, help="Optional extra MAVLink destination UDP port. Defaults to VIDEO_CONTROLS_EXTRA_PORT env.")
    parser.add_argument("--stream-name", required=True, help="Human-readable stream name (identifies drone)")
    parser.add_argument("--stream-uri", required=True, help="Video stream URI advertised to QGC")
    parser.add_argument("--drone-id", default="", help="Drone identifier for logging")
    args = parser.parse_args()
    if not args.extra_host:
        args.extra_host = os.environ.get("VIDEO_CONTROLS_EXTRA_HOST", "")
    if not args.extra_port:
        args.extra_port = int(os.environ.get("VIDEO_CONTROLS_EXTRA_PORT", "0") or "0")
    return args


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    args = parse_args()
    if not 1 <= args.sys_id <= 255:
        raise SystemExit("--sys-id must be between 1 and 255")
    if not 1 <= args.qgc_port <= 65535:
        raise SystemExit("--qgc-port must be between 1 and 65535")
    if args.extra_port and not 1 <= args.extra_port <= 65535:
        raise SystemExit("--extra-port must be between 1 and 65535")
    if args.drone_id:
        global LOG
        LOG = logging.getLogger(f"video_controls[{args.drone_id}]")

    extra_host = (args.extra_host or "").strip() or None
    extra_port = int(args.extra_port) if args.extra_port else None

    ctrl = VideoControls(
        sys_id=args.sys_id,
        comp_id=args.comp_id,
        qgc_host=args.qgc_host,
        qgc_port=args.qgc_port,
        stream_name=args.stream_name,
        stream_uri=args.stream_uri,
        extra_host=extra_host,
        extra_port=extra_port,
    )
    ctrl.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
