'use strict';

import { createSocket } from 'node:dgram';
import * as mavlink from './mavlink.js';

/**
 * Per-drone MAVLink v2 telemetry client.
 *
 * Connects to a single PX4 SITL instance over UDP (host network).
 * PX4 is started in its container with:
 *   mavlink start -u <commandPort> -o <qgcPort> -t <QGC_HOST>
 *
 * This client:
 *   - binds a UDP socket on <receivePort> to receive telemetry from PX4
 *   - sends HEARTBEATs/commands to <host>:<commandPort> so PX4 learns our address
 *     and streams telemetry back to us (while also streaming to QGC)
 *   - targets system ID <targetSystemId> (= MAV_SYS_ID, instance+1)
 *
 * Emits position updates from GLOBAL_POSITION_INT and supports uploading
 * a geofence polygon through the MAVLink mission protocol
 * (MISSION_TYPE_FENCE / MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION).
 */
export class Px4Telemetry {
  constructor({
    droneId,
    targetSystemId,
    targetComponentId = 1,
    // Port PX4 listens on for incoming MAVLink (e.g. 18571 + instance*10).
    // We send HEARTBEATs and commands TO this port so PX4 learns our address.
    commandPort,
    // Port WE bind to receive PX4 telemetry (e.g. 14560 + instance*10).
    // Must not collide with QGC's listen port (14550).
    receivePort,
    host = '127.0.0.1',
  }) {
    this.droneId = droneId;
    this.targetSystemId = targetSystemId;
    this.targetComponentId = targetComponentId;
    this.commandPort = commandPort;
    this.receivePort = receivePort;
    this.host = host;

    this.socket = null;
    this.seq = 0;
    this.connected = false;
    this.heartbeatReceived = false;
    this.armed = false;
    this.systemStatus = null; // MAV_STATE_*
    this.position = null; // { lat, lon, alt, relativeAlt, hdg, ... }
    this.homePosition = null; // { lat, lon, alt, ... }
    this.targetPosition = null; // { lat, lon, alt, coordinateFrame, typeMask }
    this.buffer = Buffer.alloc(0);

    this.onPosition = null;   // (position) => void
    this.onTargetPosition = null; // (targetPosition|null) => void
    this.onConnect = null;    // () => void
    this.onDisconnect = null; // () => void
    this.onLog = null;        // (msg) => void

    // Mission (geofence) upload state
    this.missionPromise = null;
    this.missionVertices = null;
    this.missionTimer = null;
    this._sendTimer = null;
  }

  // ------------------------------------------------------------------
  // Lifecycle
  // ------------------------------------------------------------------

  start() {
    return new Promise((resolve, reject) => {
      this.socket = createSocket('udp4');

      this.socket.on('error', (err) => {
        this._log(`socket error: ${err.message}`);
        if (this.missionReject) this.missionReject(err);
      });

      this.socket.on('message', (msg) => {
        this._onMessage(msg);
      });

      this.socket.bind(this.receivePort, () => {
        this._log(`bound to UDP receive port ${this.receivePort}`);
        // Start heartbeats to bring up the MAVLink link.
        // PX4 listens on commandPort; when it receives our heartbeat it
        // learns our address and streams telemetry back to receivePort.
        this._sendHeartbeat();
        this._sendTimer = setInterval(() => this._sendHeartbeat(), 1000);

        // Warn if no heartbeat after 5s (non-fatal)
        setTimeout(() => {
          if (!this.heartbeatReceived) {
            this._log('WARNING: no HEARTBEAT from PX4 yet; link may still come up');
          }
        }, 5000);

        resolve();
      });
    });
  }

  _nextSeq() {
    this.seq = (this.seq + 1) & 0xff;
    return this.seq;
  }

  _send(msgId, payload) {
    if (!this.socket) return;
    const frame = mavlink.encodeFrame(msgId, payload, 255, 0, this._nextSeq());
    this.socket.send(frame, 0, frame.length, this.commandPort, this.host);
  }

  _sendHeartbeat() {
    this._send(mavlink.MAV_MSG_ID.HEARTBEAT, mavlink.buildHeartbeat(255, 0));
  }

  stop() {
    if (this._sendTimer) {
      clearInterval(this._sendTimer);
      this._sendTimer = null;
    }
    if (this.missionTimer) {
      clearTimeout(this.missionTimer);
      this.missionTimer = null;
    }
    // Reject any in-flight mission upload
    if (this.missionReject) {
      this.missionReject(new Error('Telemetry client stopped'));
      this.missionPromise = null;
      this.missionResolve = null;
      this.missionReject = null;
    }
    if (this.socket) {
      this.socket.close();
      this.socket = null;
    }
    this.connected = false;
    this.heartbeatReceived = false;
  }

  // ------------------------------------------------------------------
  // Incoming message handling
  // ------------------------------------------------------------------

  _onMessage(msg) {
    const frames = mavlink.decodeFrames(msg);
    for (const frame of frames) {
      // Only accept messages from our target system
      if (frame.sysId !== this.targetSystemId) continue;

      try {
        if ([39, 40, 43, 44, 47, 51, 73].includes(frame.msgId)) {
          this._log(`rx mission msgId=${frame.msgId} sys=${frame.sysId} comp=${frame.compId}`);
        }
        switch (frame.msgId) {
          case mavlink.MAV_MSG_ID.HEARTBEAT: {
            // HEARTBEAT payload: custom_mode(u32), type(u8), autopilot(u8), base_mode(u8), system_status(u8), mavlink_version(u8)
            if (frame.payload && frame.payload.length >= 6) {
              const baseMode = frame.payload.readUInt8(6);
              const systemStatus = frame.payload.length >= 7 ? frame.payload.readUInt8(7) : null;
              this.armed = (baseMode & 128) !== 0; // MAV_MODE_FLAG_SAFETY_ARMED
              this.systemStatus = systemStatus;
            }
            if (!this.heartbeatReceived) {
              this.heartbeatReceived = true;
              this.connected = true;
              this._log(`MAVLink link up (sys ${frame.sysId}, comp ${frame.compId})`);
              // Request target position updates so the UI can show where the drone is heading.
              this._send(
                mavlink.MAV_MSG_ID.COMMAND_LONG,
                mavlink.buildCommandLong(
                  this.targetSystemId,
                  this.targetComponentId,
                  mavlink.MAV_CMD.SET_MESSAGE_INTERVAL,
                  0,
                  [mavlink.MAV_MSG_ID.POSITION_TARGET_GLOBAL_INT, 1000000, 0, 0, 0, 0, 0]
                )
              );
              if (this.onConnect) this.onConnect();
            }
            break;
          }

          case mavlink.MAV_MSG_ID.GLOBAL_POSITION_INT:
            this.position = mavlink.parseGlobalPositionInt(frame.payload);
            if (this.onPosition) this.onPosition(this.position);
            break;

          case mavlink.MAV_MSG_ID.POSITION_TARGET_GLOBAL_INT: {
            const target = mavlink.parsePositionTargetGlobalInt(frame.payload);
            // type_mask bits: 1=x(lat) ignore, 2=y(lon) ignore, 4=z(alt) ignore
            const hasLatLon = target && !(target.typeMask & 1) && !(target.typeMask & 2)
              && Number.isFinite(target.lat) && Number.isFinite(target.lon)
              && !(target.lat === 0 && target.lon === 0);
            const nextTarget = hasLatLon ? {
              lat: target.lat,
              lon: target.lon,
              alt: (target.typeMask & 4) ? null : target.alt,
              coordinateFrame: target.coordinateFrame,
              typeMask: target.typeMask,
            } : null;
            const prev = this.targetPosition;
            const changed = (!prev && nextTarget)
              || (prev && !nextTarget)
              || (prev && nextTarget && (prev.lat !== nextTarget.lat || prev.lon !== nextTarget.lon || prev.alt !== nextTarget.alt));
            this.targetPosition = nextTarget;
            if (changed) {
              this._log(nextTarget
                ? `target position: lat=${nextTarget.lat.toFixed(7)} lon=${nextTarget.lon.toFixed(7)} alt=${nextTarget.alt ?? 'n/a'}`
                : 'target position cleared');
              if (this.onTargetPosition) this.onTargetPosition(this.targetPosition);
            }
            break;
          }

          case mavlink.MAV_MSG_ID.HOME_POSITION:
            this.homePosition = mavlink.parseHomePosition(frame.payload);
            break;

          case mavlink.MAV_MSG_ID.MISSION_ACK:
            this._onMissionAck(mavlink.parseMissionAck(frame.payload));
            break;

          case mavlink.MAV_MSG_ID.PARAM_VALUE:
            this._onParamValue(mavlink.parseParamValue(frame.payload));
            break;

          case mavlink.MAV_MSG_ID.MISSION_REQUEST_INT:
            this._onMissionRequest(mavlink.parseMissionRequestInt(frame.payload), true);
            break;

          case mavlink.MAV_MSG_ID.MISSION_REQUEST:
            this._onMissionRequest(this._parseMissionRequest(frame.payload), false);
            break;
        }
      } catch (err) {
        this._log(`message handler error (msgId=${frame.msgId}): ${err.message}`);
      }
    }
  }

  // ------------------------------------------------------------------
  // Outgoing commands
  // ------------------------------------------------------------------

  /**
   * Set a PX4 parameter via MAVLink PARAM_SET.
   */
  setParam(paramId, value) {
    this._send(
      mavlink.MAV_MSG_ID.PARAM_SET,
      mavlink.buildParamSet(this.targetSystemId, this.targetComponentId, paramId, value)
    );
    this._log(`PARAM_SET ${paramId}=${value}`);
  }

  /**
   * Command the drone to fly to a global position.
   * Uses MAV_CMD_DO_REPOSITION via COMMAND_INT.
   */
  goto(lat, lon, alt = 30) {
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) {
      throw new Error('lat and lon must be finite numbers');
    }
    const safeAlt = Number.isFinite(alt) ? alt : 30;
    this._send(
      mavlink.MAV_MSG_ID.COMMAND_INT,
      mavlink.buildCommandInt(
        this.targetSystemId,
        this.targetComponentId,
        3, // MAV_FRAME_GLOBAL_RELATIVE_ALT
        mavlink.MAV_CMD.DO_REPOSITION,
        0,
        0,
        [-1, 1, 0, NaN], // speed=-1 default, bitmask=1(switch to guided/loiter as needed), radius=0, yaw=NaN
        Math.round(lat * 1e7),
        Math.round(lon * 1e7),
        safeAlt
      )
    );
    this._log(`goto lat=${lat.toFixed(7)} lon=${lon.toFixed(7)} alt=${safeAlt}`);
  }

  /**
   * Arm the drone via MAV_CMD_COMPONENT_ARM_DISARM.
   */
  arm() {
    this._send(
      mavlink.MAV_MSG_ID.COMMAND_LONG,
      mavlink.buildCommandLong(this.targetSystemId, this.targetComponentId, mavlink.MAV_CMD.COMPONENT_ARM_DISARM, 0, [1, 0, 0, 0, 0, 0, 0])
    );
    this._log('arm command sent');
  }

  /**
   * Command takeoff via MAV_CMD_NAV_TAKEOFF. Arms first for convenience.
   * @param {number} alt - takeoff altitude in meters (relative)
   */
  takeoff(alt = 10) {
    const safeAlt = Number.isFinite(alt) ? alt : 10;
    this.arm();
    // Give PX4 a moment to process arm before takeoff command.
    setTimeout(() => {
      this._send(
        mavlink.MAV_MSG_ID.COMMAND_LONG,
        mavlink.buildCommandLong(this.targetSystemId, this.targetComponentId, mavlink.MAV_CMD.NAV_TAKEOFF, 0, [0, 0, 0, NaN, NaN, NaN, safeAlt])
      );
      this._log(`takeoff command sent alt=${safeAlt}`);
    }, 500);
  }

  /**
   * Command land via MAV_CMD_NAV_LAND.
   */
  land() {
    this._send(
      mavlink.MAV_MSG_ID.COMMAND_LONG,
      mavlink.buildCommandLong(this.targetSystemId, this.targetComponentId, mavlink.MAV_CMD.NAV_LAND, 0, [0, 0, 0, NaN, 0, 0, 0])
    );
    this._log('land command sent');
  }

  /**
   * Upload a geofence polygon to PX4 via MAVLink mission protocol.
   * @param {Array<{lat:number, lon:number, alt:number}>} vertices
   *   Polygon vertices in WGS84 lat/lon and altitude (meters).
   * @param {number} action - GF_ACTION breach action:
   *   0=disabled, 1=warning, 2=loiter, 3=RTL, 4=land
   * @returns {Promise<{accepted: boolean}>}
   */
  uploadGeofence(vertices, action) {
    return new Promise((resolve, reject) => {
      if (this.missionPromise) {
        reject(new Error('Geofence upload already in progress'));
        return;
      }

      this.missionVertices = vertices;
      this.missionResolve = resolve;
      this.missionReject = reject;
      this.missionPromise = { resolve, reject };

      // Overall timeout for the whole upload handshake
      this.missionTimer = setTimeout(() => {
        this._failMission(new Error('Geofence upload timeout waiting for MISSION_ACK'));
      }, 20000);

      // Step 1: Configure breach action via PX4's actual GF_ACTION parameter
      this.setParam('GF_ACTION', action);

      // Step 2: Briefly delay, then announce the fence mission count
      setTimeout(() => this._sendMissionCount(), 500);
    });
  }

  _sendMissionCount() {
    const count = this.missionVertices.length;
    this._send(
      mavlink.MAV_MSG_ID.MISSION_COUNT,
      mavlink.buildMissionCount(
        this.targetSystemId, this.targetComponentId, count, mavlink.MAV_MISSION_TYPE.FENCE
      )
    );
    this._log(`MISSION_COUNT: ${count} fence vertices (type=FENCE)`);
  }

  // ------------------------------------------------------------------
  // Mission protocol handshake handlers
  // ------------------------------------------------------------------

  _parseMissionRequest(payload) {
    if (payload.length < 4) return null;
    // Wire order: seq(u16), target_system(u8), target_component(u8)
    return {
      seq: payload.readUInt16LE(0),
      targetSystem: payload[2],
      targetComponent: payload[3],
      missionType: mavlink.MAV_MISSION_TYPE.FENCE,
    };
  }

  _onMissionRequest(req, isInt) {
    if (!this.missionPromise || !req) return;
    if (req.missionType !== mavlink.MAV_MISSION_TYPE.FENCE) return;

    const seq = req.seq;
    if (seq < this.missionVertices.length) {
      const v = this.missionVertices[seq];
      if (isInt) {
        this._send(
          mavlink.MAV_MSG_ID.MISSION_ITEM_INT,
          mavlink.buildMissionItemInt(
            this.targetSystemId,
            this.targetComponentId,
            seq,
            mavlink.MAV_MAV_FRAME.GLOBAL,
            mavlink.MAV_CMD.NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            0,
            1,
            [this.missionVertices.length, 0, 0, 0], // param1 = vertex count
            v.lat,
            v.lon,
            v.alt,
            mavlink.MAV_MISSION_TYPE.FENCE
          )
        );
        this._log(`MISSION_ITEM_INT seq=${seq} lat=${v.lat.toFixed(7)} lon=${v.lon.toFixed(7)} alt=${v.alt.toFixed(1)}m`);
      } else {
        this._send(
          mavlink.MAV_MSG_ID.MISSION_ITEM,
          mavlink.buildMissionItem(
            this.targetSystemId,
            this.targetComponentId,
            seq,
            mavlink.MAV_MAV_FRAME.GLOBAL,
            mavlink.MAV_CMD.NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            0,
            1,
            [this.missionVertices.length, 0, 0, 0, 0], // param1 = vertex count
            v.lat,
            v.lon,
            v.alt,
            mavlink.MAV_MISSION_TYPE.FENCE
          )
        );
        this._log(`MISSION_ITEM seq=${seq} lat=${v.lat.toFixed(7)} lon=${v.lon.toFixed(7)} alt=${v.alt.toFixed(1)}m`);
      }
    } else {
      this._log('All fence vertices uploaded; awaiting MISSION_ACK');
    }
  }

  _onParamValue(val) {
    if (!val) return;
    this._log(`PARAM_VALUE ${val.paramId}=${val.paramValue}`);
  }

  _onMissionAck(ack) {
    if (!this.missionPromise) return;
    if (ack.missionType !== mavlink.MAV_MISSION_TYPE.FENCE) return;

    clearTimeout(this.missionTimer);
    this.missionTimer = null;

    if (ack.type === mavlink.MAV_MISSION_ACK.ACCEPTED) {
      this._log('Geofence upload ACCEPTED by PX4');
      this.missionPromise.resolve({ accepted: true, missionType: ack.missionType });
    } else {
      const msg = `PX4 rejected geofence: MISSION_ACK type=${ack.type}`;
      this._log(msg);
      this.missionPromise.reject(new Error(msg));
    }

    this.missionPromise = null;
    this.missionResolve = null;
    this.missionReject = null;
    this.missionVertices = null;
  }

  _failMission(err) {
    if (!this.missionPromise) return;
    clearTimeout(this.missionTimer);
    this.missionTimer = null;
    this._log(`Geofence upload failed: ${err.message}`);
    this.missionPromise.reject(err);
    this.missionPromise = null;
    this.missionResolve = null;
    this.missionReject = null;
    this.missionVertices = null;
  }

  // ------------------------------------------------------------------
  // Helpers
  // ------------------------------------------------------------------

  _log(msg) {
    const line = `[telemetry] ${this.droneId}: ${msg}`;
    if (this.onLog) this.onLog(line);
    else console.log(line);
  }
}
