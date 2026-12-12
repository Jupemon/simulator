'use strict';

/**
 * Minimal MAVLink v2 protocol implementation.
 *
 * Implements just enough of MAVLink v2 to:
 *  - frame/decode MAVLink v2 packets over UDP
 *  - send/receive HEARTBEAT, GLOBAL_POSITION_INT, HOME_POSITION
 *  - upload a geofence mission (MISSION_COUNT / MISSION_ITEM / MISSION_ACK)
 *     with mission type MAV_MISSION_TYPE_FENCE
 *  - set PX4 parameters (PARAM_SET / PARAM_VALUE) e.g. GF_ACTION
 *
 * Frame layout (MAVLink v2, unsigned, no signing):
 *
 *   STX(1) LEN(1) INC(1) SEQ(1) SYS_ID(1) COMP_ID(1) MSG_ID(3) PAYLOAD(N) CRC(2)
 *
 * CRC is CRC-16-CCITT (poly 0x1021, init 0xFFFF) over STX..end-of-payload.
 */

// ---------------------------------------------------------------------------
// MAVLink X.25 CRC (CRC-16/MCRF4XX)
// init 0xFFFF, accumulate CRC_EXTRA byte per message ID.
// ---------------------------------------------------------------------------
function x25Crc(data, crc = 0xFFFF) {
  for (let i = 0; i < data.length; i++) {
    let tmp = data[i] ^ (crc & 0xff);
    tmp = (tmp ^ (tmp << 4)) & 0xff;
    crc = (crc >>> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >>> 4);
    crc &= 0xFFFF;
  }
  return crc;
}

function crcAccumulate(crcExtra, crc = 0xFFFF) {
  return x25Crc([crcExtra & 0xff], crc);
}

const STX_V1 = 0xFE;
const STX_V2 = 0xFD;

// ---------------------------------------------------------------------------
// Message IDs (MAVLink common.xml)
// ---------------------------------------------------------------------------
const MAV_MSG_ID = {
  HEARTBEAT: 0,
  PARAM_REQUEST_READ: 20,
  PARAM_SET: 21,
  PARAM_VALUE: 22,
  GLOBAL_POSITION_INT: 33,
  MISSION_ITEM: 39,
  MISSION_REQUEST: 40,
  MISSION_SET_CURRENT: 41,
  MISSION_CURRENT: 42,
  MISSION_REQUEST_LIST: 43,
  MISSION_COUNT: 44,
  MISSION_ACK: 47,
  MISSION_REQUEST_INT: 51,
  COMMAND_INT: 75,
  COMMAND_LONG: 76,
  MISSION_ITEM_INT: 73,
  POSITION_TARGET_GLOBAL_INT: 87,
  HOME_POSITION: 242,
  CAMERA_INFORMATION: 259,
  VIDEO_STREAM_INFORMATION: 269,
  VIDEO_STREAM_STATUS: 270,
};

// CRC_EXTRA bytes for MAVLink common messages we use.
// Required for both encoding and decoding.
const CRC_EXTRA = {
  0: 50,   // HEARTBEAT
  20: 214, // PARAM_REQUEST_READ
  21: 168, // PARAM_SET
  22: 220, // PARAM_VALUE
  33: 104, // GLOBAL_POSITION_INT
  39: 254, // MISSION_ITEM
  40: 230, // MISSION_REQUEST
  41: 28,  // MISSION_SET_CURRENT
  42: 28,  // MISSION_CURRENT
  43: 132, // MISSION_REQUEST_LIST
  44: 221, // MISSION_COUNT
  47: 153, // MISSION_ACK
  51: 196, // MISSION_REQUEST_INT
  69: 243, // MANUAL_CONTROL
  73: 38,  // MISSION_ITEM_INT
  75: 158, // COMMAND_INT
  76: 152, // COMMAND_LONG
  87: 150, // POSITION_TARGET_GLOBAL_INT
  242: 104, // HOME_POSITION
  259: 92,  // CAMERA_INFORMATION
  269: 109, // VIDEO_STREAM_INFORMATION
  270: 59,  // VIDEO_STREAM_STATUS
};

// ---------------------------------------------------------------------------
// Enums
// ---------------------------------------------------------------------------
const MAV_MAV_FRAME = {
  GLOBAL: 0,
  GLOBAL_RELATIVE_ALT: 3,
};

const MAV_MISSION_TYPE = {
  MISSION: 0,
  FENCE: 1,
  RALLY: 2,
};

const MAV_MISSION_ACK = {
  ACCEPTED: 0,
  ERROR: 1,
  UNSUPPORTED: 2,
  MEDIUM: 3,
  REJECTED: 4,
  UNKNOWN: 5,
};

const MAV_PARAM_TYPE = {
  REAL32: 0,
  INT32: 1,
  UINT32: 2,
};

// ---------------------------------------------------------------------------
// Frame encode / decode
// ---------------------------------------------------------------------------

/**
 * Encode a MAVLink v2 frame.
 * @param {number} msgId
 * @param {Buffer} payload
 * @param {number} sysId - source system ID (our GCS, e.g. 255)
 * @param {number} compId - source component ID (e.g. 0)
 * @param {number} seq - sequence number (0-255)
 * @returns {Buffer}
 */
function encodeFrame(msgId, payload, sysId, compId, seq) {
  const len = payload.length;
  const buf = Buffer.allocUnsafe(10 + len + 2); // header(10) + payload + crc(2)
  let off = 0;
  buf[off++] = STX_V2;
  buf[off++] = len;
  buf[off++] = 0; // incompat_flags
  buf[off++] = 0; // compat_flags
  buf[off++] = seq & 0xff;
  buf[off++] = sysId & 0xff;
  buf[off++] = compId & 0xff;
  // MSG_ID: 3 bytes little-endian
  buf[off++] = msgId & 0xff;
  buf[off++] = (msgId >>> 8) & 0xff;
  buf[off++] = (msgId >>> 16) & 0xff;
  payload.copy(buf, off);
  off += len;
  // X.25 CRC over LEN..payload (exclude STX) + CRC_EXTRA
  let crc = x25Crc(buf.slice(1, off));
  const extra = CRC_EXTRA[msgId];
  if (extra !== undefined) crc = crcAccumulate(extra, crc);
  buf[off++] = crc & 0xff;
  buf[off++] = (crc >>> 8) & 0xff;
  return buf;
}

/**
 * Attempt to decode one or more MAVLink v1/v2 frames from a buffer.
 * Returns an array of { msgId, payload, sysId, compId, seq }.
 * Malformed bytes are skipped until a valid STX is found.
 */
function decodeFrames(buffer) {
  const frames = [];
  let off = 0;
  while (off < buffer.length) {
    // Scan for STX (v1 or v2)
    while (off < buffer.length && buffer[off] !== STX_V2 && buffer[off] !== STX_V1) off++;
    if (off >= buffer.length) break;
    const stx = buffer[off];

    if (stx === STX_V2) {
      if (off + 12 > buffer.length) break; // minimum v2 frame
      const len = buffer[off + 1];
      const frameEnd = off + 10 + len + 2;
      if (frameEnd > buffer.length) break;
      const seq = buffer[off + 4];
      const sysId = buffer[off + 5];
      const compId = buffer[off + 6];
      const msgId = buffer[off + 7] | (buffer[off + 8] << 8) | (buffer[off + 9] << 16);
      const payload = buffer.slice(off + 10, off + 10 + len);
      const crcReceived = buffer[off + 10 + len] | (buffer[off + 11 + len] << 8);
      const extra = CRC_EXTRA[msgId];
      let crc = x25Crc(buffer.slice(off + 1, off + 10 + len));
      if (extra !== undefined) crc = crcAccumulate(extra, crc);
      if (crcReceived === crc) {
        frames.push({ msgId, payload, sysId, compId, seq });
        off = frameEnd;
        continue;
      }
      off++;
      continue;
    }

    // STX_V1
    if (off + 8 > buffer.length) break; // minimum v1 frame
    const len = buffer[off + 1];
    const frameEnd = off + 6 + len + 2;
    if (frameEnd > buffer.length) break;
    const seq = buffer[off + 2];
    const sysId = buffer[off + 3];
    const compId = buffer[off + 4];
    const msgId = buffer[off + 5];
    const payload = buffer.slice(off + 6, off + 6 + len);
    const crcReceived = buffer[off + 6 + len] | (buffer[off + 7 + len] << 8);
    const extra = CRC_EXTRA[msgId];
    let crc = x25Crc(buffer.slice(off + 1, off + 6 + len));
    if (extra !== undefined) crc = crcAccumulate(extra, crc);
    if (crcReceived === crc) {
      frames.push({ msgId, payload, sysId, compId, seq });
      off = frameEnd;
      continue;
    }
    off++;
  }
  return frames;
}

// ---------------------------------------------------------------------------
// Message builders
// ---------------------------------------------------------------------------

function buildHeartbeat(sysId, compId) {
  // HEARTBEAT wire order (common.xml): custom_mode(u32), type(u8), autopilot(u8), base_mode(u8), system_status(u8), mavlink_version(u8)
  const p = Buffer.alloc(9);
  p.writeUInt32LE(0, 0); // custom_mode
  p[4] = 6; // MAV_TYPE_GCS (ground control station) — required for PX4 preflight GCS-connection check
  p[5] = 8; // MAV_AUTOPILOT_INVALID
  p[6] = 0; // base_mode
  p[7] = 4; // MAV_STATE_ACTIVE
  p[8] = 3; // mavlink_version
  return p;
}

function buildParamSet(targetSystem, targetComponent, paramId, paramValue) {
  const p = Buffer.allocUnsafe(23);
  p[0] = targetSystem & 0xff;
  p[1] = targetComponent & 0xff;
  const id = Buffer.from(paramId.slice(0, 15), 'ascii');
  id.copy(p, 2);
  // null-terminate (remaining bytes are already 0)
  p.writeFloatLE(paramValue, 18);
  p[22] = MAV_PARAM_TYPE.REAL32;
  return p;
}

function buildParamRequestRead(targetSystem, targetComponent, paramId) {
  const p = Buffer.allocUnsafe(20);
  p[0] = targetSystem & 0xff;
  p[1] = targetComponent & 0xff;
  const id = Buffer.from(paramId.slice(0, 15), 'ascii');
  id.copy(p, 2);
  p.writeInt16LE(-1, 18); // param_index = -1 (search by name)
  return p;
}

function buildMissionCount(targetSystem, targetComponent, count, missionType) {
  const p = Buffer.allocUnsafe(5);
  // Wire order: count(u16), target_system(u8), target_component(u8), mission_type(u8)
  p.writeUInt16LE(count, 0);
  p[2] = targetSystem & 0xff;
  p[3] = targetComponent & 0xff;
  p[4] = missionType & 0xff;
  return p;
}

/**
 * Build MISSION_ITEM (float lat/lon).
 * @param {number} targetSystem
 * @param {number} targetComponent
 * @param {number} seq
 * @param {number} frame - MAV_FRAME_GLOBAL (0) or GLOBAL_RELATIVE_ALT (3)
 * @param {number} command - e.g. MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION
 * @param {number} current - 0 = not current
 * @param {number} autocontinue - 1
 * @param {number[]} params - up to 5 floats (unused, set 0)
 * @param {number} x - latitude (degrees)
 * @param {number} y - longitude (degrees)
 * @param {number} z - altitude (meters)
 * @param {number} missionType - MAV_MISSION_TYPE.FENCE
 */
function buildMissionItem(targetSystem, targetComponent, seq, frame, command,
  current, autocontinue, params, x, y, z, missionType) {
  const p = Buffer.allocUnsafe(38);
  // Wire order: param1-4(f32), x(f32), y(f32), z(f32), seq(u16), command(u16),
  // target_system(u8), target_component(u8), frame(u8), current(u8), autocontinue(u8), mission_type(u8)
  for (let i = 0; i < 4; i++) p.writeFloatLE(params[i] || 0, i * 4);
  p.writeFloatLE(x, 16);
  p.writeFloatLE(y, 20);
  p.writeFloatLE(z, 24);
  p.writeUInt16LE(seq, 28);
  p.writeUInt16LE(command, 30);
  p[32] = targetSystem & 0xff;
  p[33] = targetComponent & 0xff;
  p[34] = frame & 0xff;
  p[35] = current & 0xff;
  p[36] = autocontinue & 0xff;
  p[37] = missionType & 0xff;
  return p;
}

/**
 * Build MISSION_ITEM_INT (int32 lat/lon, preferred by PX4).
 */
function buildMissionItemInt(targetSystem, targetComponent, seq, frame, command,
  current, autocontinue, params, x, y, z, missionType) {
  const p = Buffer.allocUnsafe(38);
  // param1-4
  for (let i = 0; i < 4; i++) p.writeFloatLE(params[i] || 0, i * 4);
  p.writeInt32LE(Math.round(x * 1e7), 16); // lat
  p.writeInt32LE(Math.round(y * 1e7), 20); // lon
  p.writeFloatLE(z, 24);
  p.writeUInt16LE(seq, 28);
  p.writeUInt16LE(command, 30);
  p[32] = targetSystem & 0xff;
  p[33] = targetComponent & 0xff;
  p[34] = frame & 0xff;
  p[35] = current & 0xff;
  p[36] = autocontinue & 0xff;
  p[37] = missionType & 0xff;
  return p;
}

function buildMissionRequestList(targetSystem, targetComponent, missionType) {
  const p = Buffer.allocUnsafe(3);
  p[0] = targetSystem & 0xff;
  p[1] = targetComponent & 0xff;
  p[2] = missionType & 0xff;
  return p;
}

function buildCommandLong(targetSystem, targetComponent, command, confirmation, params) {
  const p = Buffer.allocUnsafe(33);
  for (let i = 0; i < 7; i++) {
    const v = params[i];
    p.writeFloatLE(typeof v === 'number' ? v : 0, i * 4);
  }
  p.writeUInt16LE(command, 28);
  p[30] = targetSystem & 0xff;
  p[31] = targetComponent & 0xff;
  p[32] = confirmation & 0xff;
  return p;
}

function buildCommandInt(targetSystem, targetComponent, frame, command, current, autocontinue, params, x, y, z) {
  const p = Buffer.allocUnsafe(35);
  // Wire order: param1-4(f32), x(i32), y(i32), z(f32), command(u16), target_system(u8), target_component(u8), frame(u8), current(u8), autocontinue(u8)
  for (let i = 0; i < 4; i++) {
    const v = params[i];
    p.writeFloatLE(typeof v === 'number' ? v : 0, i * 4);
  }
  p.writeInt32LE(Math.round(x), 16);
  p.writeInt32LE(Math.round(y), 20);
  p.writeFloatLE(z, 24);
  p.writeUInt16LE(command, 28);
  p[30] = targetSystem & 0xff;
  p[31] = targetComponent & 0xff;
  p[32] = frame & 0xff;
  p[33] = current & 0xff;
  p[34] = autocontinue & 0xff;
  return p;
}

// ---------------------------------------------------------------------------
// Message parsers
// ---------------------------------------------------------------------------

function parseGlobalPositionInt(payload) {
  if (payload.length < 28) return null;
  return {
    timeBootMs: payload.readUInt32LE(0),
    lat: payload.readInt32LE(4) / 1e7,
    lon: payload.readInt32LE(8) / 1e7,
    alt: payload.readInt32LE(12) / 1e3, // mm -> m (AMSL)
    relativeAlt: payload.readInt32LE(16) / 1e3, // mm -> m (above home)
    vx: payload.readInt16LE(20) / 1e2,
    vy: payload.readInt16LE(22) / 1e2,
    vz: payload.readInt16LE(24) / 1e2,
    hdg: payload.readUInt16LE(26) / 1e2, // deg * 100
  };
}

function parseHomePosition(payload) {
  if (payload.length < 52) return null;
  // Wire order: latitude(i32), longitude(i32), altitude(i32), x(f32), y(f32), z(f32),
  // q(f32[4]), approach_x(f32), approach_y(f32), approach_z(f32), time_usec(u64)
  return {
    lat: payload.readInt32LE(0) / 1e7,
    lon: payload.readInt32LE(4) / 1e7,
    alt: payload.readInt32LE(8) / 1e3, // mm
    x: payload.readFloatLE(12),
    y: payload.readFloatLE(16),
    z: payload.readFloatLE(20),
    q: [
      payload.readFloatLE(24),
      payload.readFloatLE(28),
      payload.readFloatLE(32),
      payload.readFloatLE(36),
    ],
    approachX: payload.readFloatLE(40),
    approachY: payload.readFloatLE(44),
    approachZ: payload.readFloatLE(48),
  };
}

function parseParamValue(payload) {
  if (payload.length < 25) return null;
  // Wire order: param_value(f32), param_count(u16), param_index(u16), param_id(char[16]), param_type(u8)
  const idBuf = payload.slice(8, 24);
  const nullIdx = idBuf.indexOf(0);
  const paramId = nullIdx >= 0 ? idBuf.slice(0, nullIdx).toString('ascii') : idBuf.toString('ascii');
  return {
    paramId: paramId.trim(),
    paramValue: payload.readFloatLE(0),
    paramCount: payload.readUInt16LE(4),
    paramIndex: payload.readUInt16LE(6),
    paramType: payload[24],
  };
}

function parseMissionAck(payload) {
  if (payload.length < 4) return null;
  return {
    targetSystem: payload[0],
    targetComponent: payload[1],
    type: payload[2],
    missionType: payload[3],
  };
}

function parseMissionRequestInt(payload) {
  if (payload.length < 5) return null;
  // Wire order: seq(u16), target_system(u8), target_component(u8), mission_type(u8)
  return {
    seq: payload.readUInt16LE(0),
    targetSystem: payload[2],
    targetComponent: payload[3],
    missionType: payload[4],
  };
}

function parsePositionTargetGlobalInt(payload) {
  if (payload.length < 51) return null;
  // Wire order: time_boot_ms(u32), lat_int(i32), lon_int(i32), alt(f32), vx(f32), vy(f32), vz(f32),
  // afx(f32), afy(f32), afz(f32), yaw(f32), yaw_rate(f32), type_mask(u16), coordinate_frame(u8)
  return {
    timeBootMs: payload.readUInt32LE(0),
    lat: payload.readInt32LE(4) / 1e7,
    lon: payload.readInt32LE(8) / 1e7,
    alt: payload.readFloatLE(12),
    typeMask: payload.readUInt16LE(48),
    coordinateFrame: payload[50],
  };
}

function decodeMavCharArray(buf, start, len) {
  const slice = buf.slice(start, start + len);
  const nul = slice.indexOf(0);
  return (nul >= 0 ? slice.slice(0, nul) : slice).toString('utf8').replace(/\0+$/g, '').trim();
}

function parseCameraInformation(payload) {
  if (!payload || payload.length < 235) return null;
  // time_boot_ms(u32), firmware_version(u32), focal_length(f), sensor_size_h(f), sensor_size_v(f),
  // flags(u32), resolution_h(u16), resolution_v(u16), cam_definition_version(u16),
  // vendor_name[32], model_name[32], lens_id(u8), cam_definition_uri[140]
  return {
    timeBootMs: payload.readUInt32LE(0),
    firmwareVersion: payload.readUInt32LE(4),
    focalLength: payload.readFloatLE(8),
    sensorSizeH: payload.readFloatLE(12),
    sensorSizeV: payload.readFloatLE(16),
    flags: payload.readUInt32LE(20),
    resolutionH: payload.readUInt16LE(24),
    resolutionV: payload.readUInt16LE(26),
    camDefinitionVersion: payload.readUInt16LE(28),
    vendorName: decodeMavCharArray(payload, 30, 32),
    modelName: decodeMavCharArray(payload, 62, 32),
    lensId: payload.readUInt8(94),
    camDefinitionUri: decodeMavCharArray(payload, 95, 140),
  };
}

function parseVideoStreamInformation(payload) {
  if (!payload || payload.length < 213) return null;
  // framerate(f), bitrate(u32), flags(u16), resolution_h(u16), resolution_v(u16),
  // rotation(u16), hfov(u16), stream_id(u8), count(u8), type(u8), name[32], uri[160]
  return {
    framerate: payload.readFloatLE(0),
    bitrate: payload.readUInt32LE(4),
    flags: payload.readUInt16LE(8),
    resolutionH: payload.readUInt16LE(10),
    resolutionV: payload.readUInt16LE(12),
    rotation: payload.readUInt16LE(14),
    hfov: payload.readUInt16LE(16),
    streamId: payload.readUInt8(18),
    count: payload.readUInt8(19),
    type: payload.readUInt8(20),
    name: decodeMavCharArray(payload, 21, 32),
    uri: decodeMavCharArray(payload, 53, 160),
  };
}

function parseVideoStreamStatus(payload) {
  if (!payload || payload.length < 19) return null;
  // framerate(f), bitrate(u32), flags(u16), resolution_h(u16), resolution_v(u16), rotation(u16), hfov(u16), stream_id(u8)
  return {
    framerate: payload.readFloatLE(0),
    bitrate: payload.readUInt32LE(4),
    flags: payload.readUInt16LE(8),
    resolutionH: payload.readUInt16LE(10),
    resolutionV: payload.readUInt16LE(12),
    rotation: payload.readUInt16LE(14),
    hfov: payload.readUInt16LE(16),
    streamId: payload.readUInt8(18),
  };
}

// ---------------------------------------------------------------------------
// Command IDs (MAVLink common / PX4 extensions)
// ---------------------------------------------------------------------------
const MAV_CMD = {
  NAV_TAKEOFF: 22,
  NAV_LAND: 21,
  COMPONENT_ARM_DISARM: 400,
  NAV_FENCE_POLYGON_VERTEX_INCLUSION: 5001,
  NAV_FENCE_POLYGON_VERTEX_EXCLUSION: 5002,
  DO_REPOSITION: 192,
  SET_MESSAGE_INTERVAL: 511,
};

export {
  x25Crc,
  crcAccumulate,
  encodeFrame,
  decodeFrames,
  MAV_MSG_ID,
  MAV_MAV_FRAME,
  MAV_MISSION_TYPE,
  MAV_MISSION_ACK,
  MAV_PARAM_TYPE,
  MAV_CMD,
  buildHeartbeat,
  buildParamSet,
  buildParamRequestRead,
  buildMissionCount,
  buildMissionItem,
  buildMissionItemInt,
  buildMissionRequestList,
  buildCommandLong,
  buildCommandInt,
  parseGlobalPositionInt,
  parseHomePosition,
  parseParamValue,
  parseMissionAck,
  parseMissionRequestInt,
  parsePositionTargetGlobalInt,
  parseCameraInformation,
  parseVideoStreamInformation,
  parseVideoStreamStatus,
};
