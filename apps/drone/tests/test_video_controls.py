import os
import sys
import types

# Ensure module can be imported from apps/drone
HERE = os.path.dirname(__file__)
DRONE_DIR = os.path.abspath(os.path.join(HERE, '..'))
if DRONE_DIR not in sys.path:
    sys.path.insert(0, DRONE_DIR)

import video_controls as vc


class FakeSocket:
    def __init__(self):
        self.sent = []
        self.bound = None
        self.blocking = None

    def setblocking(self, value):
        self.blocking = value

    def bind(self, addr):
        self.bound = addr

    def sendto(self, data, addr):
        self.sent.append((addr, data))

    def close(self):
        pass


def test_video_controls_sends_to_qgc_and_extra_destination():
    ctrl = vc.VideoControls(
        sys_id=7,
        comp_id=100,
        qgc_host='127.0.0.1',
        qgc_port=14550,
        stream_name='drone-7',
        stream_uri='udp://0.0.0.0:15607',
        extra_host='127.0.0.1',
        extra_port=14690,
    )
    fake = FakeSocket()
    ctrl.sock = fake

    ctrl.send_heartbeat()

    assert fake.sent, 'expected at least one send'
    addrs = [addr for addr, _ in fake.sent]
    assert ('127.0.0.1', 14550) in addrs
    assert ('127.0.0.1', 14690) in addrs
    # same frame sent to both
    payloads = [data for _, data in fake.sent]
    assert len(payloads) == 2
    assert payloads[0] == payloads[1]
    # MAVLink v2 magic
    assert payloads[0][0] == 0xFD


def test_video_controls_does_not_duplicate_when_extra_matches_qgc():
    ctrl = vc.VideoControls(
        sys_id=1,
        comp_id=100,
        qgc_host='127.0.0.1',
        qgc_port=14550,
        stream_name='drone-1',
        stream_uri='udp://0.0.0.0:15600',
        extra_host='127.0.0.1',
        extra_port=14550,
    )
    fake = FakeSocket()
    ctrl.sock = fake
    ctrl.send_heartbeat()
    addrs = [addr for addr, _ in fake.sent]
    assert addrs == [('127.0.0.1', 14550)]


def test_parse_args_reads_extra_env(monkeypatch):
    monkeypatch.setenv('VIDEO_CONTROLS_EXTRA_HOST', '10.0.0.5')
    monkeypatch.setenv('VIDEO_CONTROLS_EXTRA_PORT', '14690')
    monkeypatch.setattr(sys, 'argv', [
        'video_controls.py',
        '--sys-id', '3',
        '--stream-name', 'x',
        '--stream-uri', 'udp://0.0.0.0:15603',
    ])
    args = vc.parse_args()
    assert args.extra_host == '10.0.0.5'
    assert args.extra_port == 14690
