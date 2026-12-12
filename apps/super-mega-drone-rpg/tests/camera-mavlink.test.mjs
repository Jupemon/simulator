import test from 'node:test';
import assert from 'node:assert/strict';
import * as mavlink from '../mavlink.js';

function u32(v) { const b = Buffer.alloc(4); b.writeUInt32LE(v>>>0,0); return b; }
function u16(v) { const b = Buffer.alloc(2); b.writeUInt16LE(v&0xffff,0); return b; }
function u8(v) { return Buffer.from([v&0xff]); }
function i8(v) { return Buffer.from([v&0xff]); }
function f32(v) { const b = Buffer.alloc(4); b.writeFloatLE(v,0); return b; }
function chars(str, len) { const b = Buffer.alloc(len); Buffer.from(String(str), 'utf8').copy(b); return b; }

test('parseCameraInformation decodes basic fields', () => {
  const payload = Buffer.concat([
    u32(1234),        // time_boot_ms
    u32(1),           // firmware_version
    f32(4.2),         // focal_length
    f32(6.17),        // sensor_size_h
    f32(4.55),        // sensor_size_v
    u32(0),           // flags
    u16(1920),        // resolution_h
    u16(1080),        // resolution_v
    u16(0),           // cam_definition_version
    chars('SimVendor', 32),
    chars('SimCamera', 32),
    u8(0),            // lens_id
    chars('', 140),   // cam_definition_uri
  ]);
  const info = mavlink.parseCameraInformation(payload);
  assert.ok(info);
  assert.equal(info.vendorName, 'SimVendor');
  assert.equal(info.modelName, 'SimCamera');
  assert.equal(info.resolutionH, 1920);
  assert.equal(info.resolutionV, 1080);
});

test('parseVideoStreamInformation decodes stream name/uri', () => {
  const payload = Buffer.concat([
    f32(30),          // framerate
    u32(1000000),     // bitrate
    u16(1),           // flags (running)
    u16(1280),        // resolution_h
    u16(720),         // resolution_v
    u16(0),           // rotation
    u16(90),          // hfov
    u8(1),            // stream_id
    u8(1),            // count
    u8(1),            // type RTP_UDP
    chars('drone-1', 32),
    chars('udp://0.0.0.0:15600', 160),
  ]);
  const info = mavlink.parseVideoStreamInformation(payload);
  assert.ok(info);
  assert.equal(info.name, 'drone-1');
  assert.equal(info.uri, 'udp://0.0.0.0:15600');
  assert.equal(info.streamId, 1);
  assert.equal(info.flags, 1);
});

test('parseVideoStreamStatus decodes status', () => {
  const payload = Buffer.concat([
    f32(24), u32(500000), u16(1), u16(640), u16(360), u16(0), u16(90), u8(1)
  ]);
  const st = mavlink.parseVideoStreamStatus(payload);
  assert.ok(st);
  assert.equal(st.streamId, 1);
  assert.equal(st.resolutionH, 640);
  assert.equal(st.resolutionV, 360);
});

test('decodeFrames decodes encoded camera stream info frame (CRC extra present)', () => {
  const payload = Buffer.concat([
    f32(30), u32(1000000), u16(1), u16(1280), u16(720), u16(0), u16(90), u8(1), u8(1), u8(1),
    chars('x500_mono_cam_0', 32),
    chars('udp://0.0.0.0:15600', 160),
  ]);
  const frame = mavlink.encodeFrame(mavlink.MAV_MSG_ID.VIDEO_STREAM_INFORMATION, payload, 7, 100);
  const frames = mavlink.decodeFrames(frame);
  assert.equal(frames.length, 1);
  assert.equal(frames[0].msgId, mavlink.MAV_MSG_ID.VIDEO_STREAM_INFORMATION);
  assert.equal(frames[0].sysId, 7);
  assert.equal(frames[0].compId, 100);
  const info = mavlink.parseVideoStreamInformation(frames[0].payload);
  assert.equal(info.name, 'x500_mono_cam_0');
  assert.equal(info.uri, 'udp://0.0.0.0:15600');
});
