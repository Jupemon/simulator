import http from 'node:http';
import https from 'node:https';
import net from 'node:net';
import { spawn } from 'node:child_process';
import { randomUUID } from 'node:crypto';
import { WebSocketServer } from 'ws';
import rclnodejs from 'rclnodejs';
import { readFile, readdir } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));
const initialDroneModel = process.env.DRONE_MODEL || 'x500_mono_cam_0';
const initialDroneModelMatch = /^(.*)_(\d+)$/.exec(initialDroneModel);
const droneModelBase = initialDroneModelMatch?.[1] || initialDroneModel;
const config = {
  port: Number(process.env.PORT || 8080),
  world: process.env.GZ_WORLD || 'default',
  // GPS coordinate represented by Gazebo world position x=0, y=0 in the Oulu map.
  originLat: Number(process.env.ORIGIN_LAT || 65.01949211081944),
  originLon: Number(process.env.ORIGIN_LON || 25.490682956861942),
  mapSouthWestLat: Number(process.env.MAP_SW_LAT || 65.0193505),
  mapSouthWestLon: Number(process.env.MAP_SW_LON || 25.4906266),
  mapWidth: Number(process.env.MAP_WIDTH_M || 1611.48),
  mapHeight: Number(process.env.MAP_HEIGHT_M || 1204.11),
  offsetX: Number(process.env.MAP_OFFSET_X ?? 0),
  offsetY: Number(process.env.MAP_OFFSET_Y ?? 0),
  markerZ: Number(process.env.MARKER_Z || 12),
  px4Directory: process.env.PX4_DIR || path.join(process.env.HOME || '', 'PX4-Autopilot'),
  px4GzEnv: process.env.PX4_GZ_ENV
    || path.join(process.env.PX4_DIR || path.join(process.env.HOME || '', 'PX4-Autopilot'), 'build/px4_sitl_default/rootfs/gz_env.sh'),
  px4SimModel: process.env.PX4_SIM_MODEL || `gz_${droneModelBase}`,
  px4RestartCommand: process.env.PX4_RESTART_COMMAND || null,
  px4MavlinkCommand: process.env.PX4_MAVLINK_COMMAND
    || 'mavlink start -u {port} -o 14555 -t 192.168.1.205 -p',
  dronePollMs: Number(process.env.DRONE_POLL_MS || 1000),
  videoPort: Number(process.env.VIDEO_UDP_PORT || 5600),
  videoForwardTargets: (process.env.VIDEO_FORWARD_TARGETS === undefined
    ? '192.168.1.205:5600'
    : process.env.VIDEO_FORWARD_TARGETS)
    .split(',').map((target) => target.trim()).filter((target) => target && !['off', 'none'].includes(target.toLowerCase())),
  rosTopic: process.env.ROS_TOPIC || '/phone/gps/fix',
  actorPathTopic: process.env.ROS_ACTOR_PATH_TOPIC || '/cmd_path',
  rosNodeName: process.env.ROS_NODE_NAME || 'phone_location_emitter',
  frameId: process.env.ROS_FRAME_ID || 'phone_gps',
};
const droneInstanceStart = Number(initialDroneModelMatch?.[2] || 0);
let nextDroneInstance = droneInstanceStart + 1;
const markerPrefix = 'phone_location_marker';
const users = new Map();
const userNames = new Map();
let latest = null;
const drones = new Map([[initialDroneModel, {
  model: initialDroneModel,
  instance: droneInstanceStart,
  session: process.env.PX4_TMUX_SESSION || null,
  pose: null,
  status: 'ready',
  mavlinkStatus: 'unknown',
  commands: { gyro: 'unknown', gps: 'unknown' },
}]]);
const managedPx4Sessions = new Set();
const droneBackgroundOperations = new Set();
let nextPhoneNumber = 1;
let gazeboQueue = Promise.resolve();
let latestVideoFrame = null;
let videoFrameAt = 0;
let videoProcess = null;
const videoClients = new Set();
let droneOperation = Promise.resolve();
let px4Operation = Promise.resolve();

await rclnodejs.init();
const rosNode = new rclnodejs.Node(config.rosNodeName);
const gpsPublisher = rosNode.createPublisher('sensor_msgs/msg/NavSatFix', config.rosTopic);
const actorPathPublisher = rosNode.createPublisher('geometry_msgs/msg/PoseArray', config.actorPathTopic);
rosNode.spin();
console.log(`ROS 2 publisher ready: ${config.rosTopic} [sensor_msgs/msg/NavSatFix]`);
console.log(`ROS 2 actor waypoint publisher ready: ${config.actorPathTopic} [geometry_msgs/msg/PoseArray]`);

function publishGpsFix(latitude, longitude, altitude = 0, frameId = config.frameId) {
  const now = Date.now();
  const sec = Math.floor(now / 1000);
  const nanosec = (now % 1000) * 1_000_000;
  gpsPublisher.publish({
    header: { stamp: { sec, nanosec }, frame_id: frameId },
    status: { status: 0, service: 1 }, // STATUS_FIX, SERVICE_GPS
    latitude,
    longitude,
    altitude: Number.isFinite(altitude) ? altitude : 0,
    position_covariance: [0, 0, 0, 0, 0, 0, 0, 0, 0],
    position_covariance_type: 0, // COVARIANCE_TYPE_UNKNOWN
  });
}

function publishActorWaypoint(position) {
  const now = Date.now();
  actorPathPublisher.publish({
    header: {
      stamp: { sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1_000_000 },
      frame_id: 'map',
    },
    poses: [{
      position: { x: position.x, y: position.y, z: 0 },
      orientation: { x: 0, y: 0, z: 0, w: 1 },
    }],
  });
}

function toWorldPosition(latitude, longitude) {
  // Local tangent-plane approximation; suitable for this city-scale map.
  const earthRadius = 6378137;
  const rad = Math.PI / 180;
  return {
    x: config.offsetX + earthRadius * (longitude - config.originLon) * rad * Math.cos(config.originLat * rad),
    y: config.offsetY + earthRadius * (latitude - config.originLat) * rad,
    z: config.markerZ,
  };
}

function runGazebo(args) {
  return new Promise((resolve, reject) => {
    const child = spawn(process.env.GZ_CMD || 'gz', args, { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => code === 0 ? resolve(stdout.trim()) : reject(new Error(stderr.trim() || `gz exited with code ${code}`)));
  });
}

async function listGazeboModels() {
  const output = await runGazebo(['model', '--list']);
  return output.split(/\r?\n/).map((line) => line.trim().replace(/^Model:\s*/, '')).filter(Boolean);
}

async function discoverExistingDrones() {
  const [modelOutput, sessionOutput] = await Promise.all([
    listGazeboModels(),
    listPx4TmuxSessions().catch((error) => {
      console.warn(`Could not list PX4 sessions during drone discovery: ${error.message}`);
      return [];
    }),
  ]);
  const suffixPattern = new RegExp(`^${droneModelBase.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}_(\\d+)$`);
  for (const model of modelOutput) {
    const match = suffixPattern.exec(model);
    if (!match || drones.has(model)) continue;
    const instance = Number(match[1]);
    const session = sessionOutput.includes(`oulu_px4_${instance}`) ? `oulu_px4_${instance}` : null;
    if (session) managedPx4Sessions.add(session);
    drones.set(model, {
      model,
      instance,
      session,
      paneTarget: null,
      managedWindow: false,
      pose: null,
      status: 'ready',
      mavlinkStatus: 'unknown',
      commands: { gyro: 'unknown', gps: 'unknown' },
    });
  }
  const initialSession = drones.get(initialDroneModel);
  if (initialSession && process.env.PX4_TMUX_SESSION) {
    initialSession.session = process.env.PX4_TMUX_SESSION;
  } else if (initialSession) {
    const unmanagedSessions = sessionOutput.filter((session) => !managedPx4Sessions.has(session));
    if (unmanagedSessions.length === 1) initialSession.session = unmanagedSessions[0];
  }
}

async function setMarkerPose(markerName, position) {
  const req = `name: ${JSON.stringify(markerName)} position { x: ${position.x} y: ${position.y} z: ${position.z} } orientation { w: 1 }`;
  const response = await runGazebo(['service', '-s', `/world/${config.world}/set_pose`, '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req]);
  return /\bdata:\s*true\b/.test(response);
}

async function deleteMarker(markerName) {
  // Gazebo Entity.Type.MODEL is 2. The marker is a model created by createMarker().
  const req = `type: 2 name: ${JSON.stringify(markerName)}`;
  const response = await runGazebo(['service', '-s', `/world/${config.world}/remove`, '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req]);
  return /\bdata:\s*true\b/.test(response);
}

async function createMarker(markerName, position) {
  const sdf = `<sdf version="1.9"><model name="${markerName}"><static>true</static><pose>${position.x} ${position.y} ${position.z} 0 0 0</pose><link name="link"><visual name="visual"><geometry><sphere><radius>1</radius></sphere></geometry><material><ambient>1 0.08 0.03 1</ambient><diffuse>1 0.08 0.03 1</diffuse><emissive>0.8 0.02 0.01 1</emissive></material></visual></link></model></sdf>`;
  const req = `sdf: ${JSON.stringify(sdf)}`;
  const response = await runGazebo(['service', '-s', `/world/${config.world}/create`, '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', req]);
  return /\bdata:\s*true\b/.test(response);
}

function droneControlSnapshot() {
  const droneList = [...drones.values()].map(({ model, instance, pose, session, commands, status, mavlinkStatus, mavlinkLocalPort, statusError, px4ShellReady }) => ({
    model,
    instance,
    available: Boolean(pose),
    pose,
    px4Available: Boolean(status !== 'starting' && status !== 'stopping'),
    commands,
    status,
    mavlinkStatus,
    mavlinkLocalPort,
    statusError,
  }));
  return { available: droneList.some((entry) => entry.available), drones: droneList };
}

function shellQuote(value) {
  return `'${String(value).replaceAll("'", "'\\''")}'`;
}

function runTmux(args) {
  return new Promise((resolve, reject) => {
    const child = spawn('tmux', args, { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => code === 0
      ? resolve(stdout.trim())
      : reject(new Error(stderr.trim() || `tmux exited with code ${code}`)));
  });
}

function runTcpCommand(command) {
  return new Promise((resolve, reject) => {
    const client = new net.Socket();
    let connected = false;
    client.connect(9999, '127.0.0.1', () => {
      connected = true;
      client.write(command + '\n');
    });
    client.on('data', () => {
      // Acknowledgment received
    });
    client.on('error', (err) => {
      reject(new Error(`TCP command failed: ${err.message}`));
    });
    client.on('close', () => {
      if (!connected) {
        reject(new Error('TCP connection failed'));
      } else {
        resolve();
      }
    });
    setTimeout(() => {
      if (!connected) {
        reject(new Error('TCP connection timeout'));
      }
      client.destroy();
    }, 5000);
  });
}

async function listPx4TmuxSessions() {
  let output;
  try {
    output = await runTmux(['list-sessions', '-F', '#{session_name}']);
  } catch (error) {
    return [];
  }
  return output.split('\n').filter((name) => name.startsWith('oulu_px4_'));
}

async function resolveDroneSession(droneEntry) {
  const sessions = await listPx4TmuxSessions();
  if (droneEntry.model === initialDroneModel) {
    const configuredSession = process.env.PX4_TMUX_SESSION;
    if (configuredSession) {
      if (!configuredSession.startsWith('oulu_px4_')) throw new Error('PX4_TMUX_SESSION must name an oulu_px4_* tmux session.');
      if (!sessions.includes(configuredSession)) throw new Error(`Configured PX4 tmux session "${configuredSession}" is not running.`);
      droneEntry.session = configuredSession;
      return configuredSession;
    }
  }
  if (droneEntry.session && sessions.includes(droneEntry.session)) return droneEntry.session;
  if (droneEntry.model === initialDroneModel) {
    const unmanagedSessions = sessions.filter((session) => !managedPx4Sessions.has(session));
    if (unmanagedSessions.length === 1) {
      droneEntry.session = unmanagedSessions[0];
      return unmanagedSessions[0];
    }
    if (unmanagedSessions.length > 1) throw new Error(`Could not identify the PX4 session for ${droneEntry.model}; set PX4_TMUX_SESSION.`);
  }
  throw new Error(`No active PX4 tmux session is associated with ${droneEntry.model}.`);
}

async function px4ProcessGroups(target) {
  const panePid = Number(await runTmux(['display-message', '-p', '-t', target, '#{pane_pid}']));
  const processIds = (await readdir('/proc')).filter((entry) => /^\d+$/.test(entry));
  const processes = (await Promise.all(processIds.map(async (entry) => {
    try {
      const stat = await readFile(`/proc/${entry}/stat`, 'utf8');
      const fields = stat.slice(stat.lastIndexOf(')') + 2).trim().split(/\s+/);
      return { pid: Number(entry), parent: Number(fields[1]), group: Number(fields[2]) };
    } catch {
      return null;
    }
  }))).filter(Boolean);
  const pane = processes.find((entry) => entry.pid === panePid);
  if (!pane) throw new Error(`Could not inspect PX4 tmux pane ${target}.`);

  const descendants = new Set([panePid]);
  for (let changed = true; changed;) {
    changed = false;
    for (const entry of processes) {
      if (descendants.has(entry.parent) && !descendants.has(entry.pid)) {
        descendants.add(entry.pid);
        changed = true;
      }
    }
  }
  return [...new Set(processes
    .filter((entry) => descendants.has(entry.pid) && Number.isInteger(entry.group)
      && entry.group > 1 && entry.group !== pane.group)
    .map((entry) => entry.group))];
}

function signalProcessGroup(group, signal) {
  try {
    process.kill(-group, signal);
    return true;
  } catch (error) {
    if (error.code === 'ESRCH') return false;
    throw error;
  }
}

function processGroupExists(group) {
  try {
    process.kill(-group, 0);
    return true;
  } catch (error) {
    return error.code !== 'ESRCH';
  }
}

async function stopPx4InTmux(target) {
  const groups = await px4ProcessGroups(target);
  for (const group of groups) signalProcessGroup(group, 'SIGINT');

  const deadline = Date.now() + 5000;
  while (groups.some(processGroupExists) && Date.now() < deadline) {
    await new Promise((resolve) => setTimeout(resolve, 100));
  }
  for (const group of groups.filter(processGroupExists)) signalProcessGroup(group, 'SIGTERM');
  for (let attempt = 0; attempt < 20 && groups.some(processGroupExists); attempt += 1) {
    await new Promise((resolve) => setTimeout(resolve, 100));
  }
  for (const group of groups.filter(processGroupExists)) signalProcessGroup(group, 'SIGKILL');
  for (let attempt = 0; attempt < 20 && groups.some(processGroupExists); attempt += 1) {
    await new Promise((resolve) => setTimeout(resolve, 100));
  }
  if (groups.some(processGroupExists)) throw new Error(`Could not completely stop PX4 process groups in tmux pane ${target}.`);
}

async function waitForPx4ShellPrompt(target, restartMarker, deadline) {
  let lastPane = '';
  while (Date.now() < deadline) {
    lastPane = await runTmux(['capture-pane', '-p', '-t', target, '-S', '-']);
    const markerIndex = lastPane.lastIndexOf(restartMarker);
    if (markerIndex >= 0 && /(?:^|\n)\s*pxh>\s*/m.test(lastPane.slice(markerIndex))) return;
    await new Promise((resolve) => setTimeout(resolve, 500));
  }
  throw new Error(`PX4 did not reach its shell prompt in tmux pane ${target}. Recent PX4 output: ${lastPane.trim().slice(-800) || '(empty)'}`);
}

function px4MavlinkSettings(instance) {
  const defaultPort = 18670 + instance;
  const command = config.px4MavlinkCommand.replaceAll('{port}', String(defaultPort));
  const port = /(?:^|\s)-u\s+(\d+)(?=\s|$)/.exec(command)?.[1];
  const remotePort = /(?:^|\s)-o\s+(\d+)(?=\s|$)/.exec(command)?.[1];
  if (!port) throw new Error('PX4_MAVLINK_COMMAND must specify a local UDP port with "-u <port>".');
  if (Number(port) < 1 || Number(port) > 65535) throw new Error(`PX4 MAVLink UDP port ${port} is outside the valid range 1-65535.`);
  if (!remotePort) throw new Error('PX4_MAVLINK_COMMAND must specify a remote UDP port with "-o <port>".');
  if (Number(remotePort) < 1 || Number(remotePort) > 65535) throw new Error(`PX4 MAVLink remote UDP port ${remotePort} is outside the valid range 1-65535.`);
  return { command, port, remotePort, hasPortPlaceholder: config.px4MavlinkCommand.includes('{port}') };
}

function px4RestartCommand(instance, model) {
  const pose = `${5 + (instance - droneInstanceStart) * 5},20,30,0,0,0`;
  if (config.px4RestartCommand) {
    return `export OULU_PX4_INSTANCE=${instance} OULU_GAZEBO_MODEL=${shellQuote(model)} PX4_GZ_MODEL_POSE=${shellQuote(pose)} && ${config.px4RestartCommand}`;
  }

  const buildDirectory = path.join(config.px4Directory, 'build/px4_sitl_default');
  const instanceDirectory = path.join(buildDirectory, `instance_${instance}`);
  return [
    `mkdir -p ${shellQuote(instanceDirectory)}`,
    `cd ${shellQuote(instanceDirectory)}`,
    `. ${shellQuote(config.px4GzEnv)}`,
    `export PX4_SIM_MODEL=${shellQuote(config.px4SimModel)} PX4_GZ_STANDALONE=1 PX4_GZ_MODEL_POSE=${shellQuote(pose)}`,
    `exec ${shellQuote(path.join(buildDirectory, 'bin/px4'))} -i ${instance} ${shellQuote(path.join(buildDirectory, 'etc'))}`,
  ].join(' && ');
}

async function startPx4Mavlink(target, restartMarker, initialSettings) {
  const maxAttempts = initialSettings.hasPortPlaceholder ? 32 : 1;
  let lastOutput = '';
  for (let attempt = 0; attempt < maxAttempts; attempt += 1) {
    const port = Number(initialSettings.port) + attempt;
    const command = initialSettings.command.replace(/(^|\s)-u\s+\d+(?=\s|$)/, `$1-u ${port}`);
    console.log(`Starting PX4 QGroundControl MAVLink in tmux pane ${target}: ${command}`);
    await runTmux(['send-keys', '-t', target, '-l', command]);
    await runTmux(['send-keys', '-t', target, 'Enter']);

    const deadline = Date.now() + 5000;
    let bindFailed = false;
    while (Date.now() < deadline) {
      const pane = await runTmux(['capture-pane', '-J', '-p', '-t', target, '-S', '-']);
      const restartIndex = pane.lastIndexOf(restartMarker);
      const commandIndex = pane.lastIndexOf(command);
      if (restartIndex < 0 || commandIndex < restartIndex) {
        await new Promise((resolve) => setTimeout(resolve, 250));
        continue;
      }
      const commandOutput = pane.slice(commandIndex + command.length);
      lastOutput = commandOutput.trim().slice(-800);
      if (new RegExp(`on udp port ${port} remote port ${initialSettings.remotePort}`, 'i').test(commandOutput)) {
        return { port, remotePort: initialSettings.remotePort };
      }
      if (/\[mavlink\].*bind failed: Address already in use/i.test(commandOutput)) {
        bindFailed = true;
        break;
      }
      if (/ERROR \[mavlink\].*(invalid|failed)/i.test(commandOutput)) {
        throw new Error(`PX4 rejected its QGroundControl MAVLink command: ${lastOutput}`);
      }
      await new Promise((resolve) => setTimeout(resolve, 250));
    }
    if (!bindFailed) {
      const pane = await runTmux(['capture-pane', '-J', '-p', '-t', target, '-S', '-']);
      lastOutput = pane.trim().slice(-800) || lastOutput || '(empty)';
      throw new Error(`PX4 did not confirm the QGroundControl MAVLink link on UDP ${port} to ${initialSettings.remotePort}. Recent PX4 output: ${lastOutput}`);
    }
    console.warn(`PX4 MAVLink local UDP ${port} is already in use; trying the next local port.`);
  }
  throw new Error(`No free PX4 MAVLink local UDP port was found after ${maxAttempts} attempts. Recent PX4 output: ${lastOutput}`);
}

async function deleteDroneEntity(model) {
  const req = `type: 2 name: ${JSON.stringify(model)}`;
  const response = await runGazebo([
    'service', '-s', `/world/${config.world}/remove/blocking`,
    '--reqtype', 'gz.msgs.Entity', '--reptype', 'gz.msgs.Boolean',
    '--timeout', '10000', '--req', req,
  ]);
  if (!/\bdata:\s*true\b/.test(response)) {
    throw new Error(`Gazebo could not remove drone ${model} from world ${config.world}.`);
  }
}

async function waitForDronePose(droneEntry, deadline) {
  let lastError;
  while (Date.now() < deadline) {
    try {
      return await readDronePose(droneEntry.model);
    } catch (error) {
      lastError = error;
      await new Promise((resolve) => setTimeout(resolve, 500));
    }
  }
  throw new Error(`Gazebo did not report drone ${droneEntry.model} within 180 seconds${lastError ? `: ${lastError.message}` : ''}.`);
}

async function createDrone() {
  const px4ModelBase = config.px4SimModel.replace(/^gz_/, '');
  if (px4ModelBase !== droneModelBase) {
    throw new Error(`PX4 model ${config.px4SimModel} does not match Gazebo drone name prefix ${droneModelBase}.`);
  }

  const baseDrone = drones.get(initialDroneModel);
  if (!baseDrone) throw new Error(`Initial drone ${initialDroneModel} is not registered.`);
  const session = await resolveDroneSession(baseDrone);
  const existingModels = new Set(await listGazeboModels());
  let instance = nextDroneInstance;
  while (true) {
    const candidateModel = `${droneModelBase}_${instance}`;
    if (!drones.has(candidateModel) && !existingModels.has(candidateModel)) break;
    instance += 1;
  }
  nextDroneInstance = instance + 1;
  const model = `${droneModelBase}_${instance}`;
  const mavlink = px4MavlinkSettings(instance);
  const nextRestartCommand = px4RestartCommand(instance, model);
  const windowName = `px4_${instance}`;
  const paneTarget = `${session}:${windowName}.0`;
  await runTmux([
    'new-window', '-d', '-t', session,
    '-n', windowName, '-c', config.px4Directory,
  ]);
  const droneEntry = {
    model, instance, session, paneTarget, managedWindow: true, pose: null,
    status: 'starting', mavlinkStatus: 'pending',
    px4ShellReady: false,
    commands: { gyro: 'unknown', gps: 'unknown' },
  };
  const target = paneTarget;
  const restartMarker = `PX4_START_${randomUUID()}`;
  const restartCommand = `printf '\\n${restartMarker}\\n' && export OULU_SIMULATION_SESSION=${shellQuote(session)} OULU_PX4_INSTANCE=${instance} OULU_GAZEBO_MODEL=${shellQuote(model)} && ${nextRestartCommand}`;
  managedPx4Sessions.add(session);
  try {
    await runTmux(['send-keys', '-t', target, '-l', restartCommand]);
    await runTmux(['send-keys', '-t', target, 'Enter']);
  } catch (error) {
    try {
      await runTmux(['kill-window', '-t', target]);
    } catch (killError) {
      console.error(`Could not remove PX4 window ${target} after launch failed: ${killError.message}`);
    }
    throw error;
  }

  const startup = finishDroneStartup(droneEntry, restartMarker, mavlink);
  droneBackgroundOperations.add(startup);
  void startup.then(
    () => droneBackgroundOperations.delete(startup),
    (error) => {
      droneEntry.status = 'error';
      droneEntry.mavlinkStatus = 'failed';
      droneEntry.statusError = error.message;
      droneBackgroundOperations.delete(startup);
      broadcastDashboard();
      console.error(`PX4 startup failed for ${droneEntry.model}: ${error.message}`);
    },
  );
  return droneEntry;
}

async function finishDroneStartup(droneEntry, restartMarker, mavlink) {
  const deadline = Date.now() + 180000;
  const poseTask = waitForDronePose(droneEntry, deadline).then((pose) => {
    droneEntry.pose = pose;
    drones.set(droneEntry.model, droneEntry);
    broadcastDashboard();
  });
  const mavlinkTask = (async () => {
    await waitForPx4ShellPrompt(droneEntry.paneTarget, restartMarker, deadline);
    droneEntry.px4ShellReady = true;
    droneEntry.mavlinkStatus = 'starting';
    broadcastDashboard();
    const link = await startPx4Mavlink(droneEntry.paneTarget, restartMarker, mavlink);
    droneEntry.mavlinkStatus = 'connected';
    droneEntry.mavlinkLocalPort = link.port;
    console.log(`PX4 drone ${droneEntry.model} is ready; QGroundControl MAVLink uses local UDP ${link.port} and remote UDP ${link.remotePort}.`);
  })();
  const results = await Promise.allSettled([poseTask, mavlinkTask]);
  const poseFailure = results[0].status === 'rejected' ? results[0].reason : null;
  const mavlinkFailure = results[1].status === 'rejected' ? results[1].reason : null;
  if (poseFailure || mavlinkFailure) {
    droneEntry.status = 'error';
    if (mavlinkFailure) droneEntry.mavlinkStatus = 'failed';
    droneEntry.statusError = [
      poseFailure?.message,
      mavlinkFailure?.message,
    ].filter(Boolean).join(' ');
    console.error(`PX4 startup failed for ${droneEntry.model}: ${droneEntry.statusError}`);
  } else {
    droneEntry.status = 'ready';
  }
  if (drones.has(droneEntry.model)) broadcastDashboard();
}

async function deleteDrone(model) {
  const droneEntry = drones.get(model);
  if (!droneEntry) throw new Error(`Drone ${model} is not registered.`);
  if (droneEntry.status === 'starting' || droneEntry.status === 'stopping') {
    throw new Error(`Drone ${model} is still ${droneEntry.status}.`);
  }
  const session = await resolveDroneSession(droneEntry);
  const target = droneEntry.paneTarget || `${session}:0.0`;
  droneEntry.status = 'stopping';
  droneEntry.pose = null;
  broadcastDashboard();
  try {
    await stopPx4InTmux(target);
    await deleteDroneEntity(model);
    if (droneEntry.managedWindow) await runTmux(['kill-window', '-t', target]);
    drones.delete(model);
    broadcastDashboard();
    return { model, session };
  } catch (error) {
    droneEntry.status = 'error';
    droneEntry.statusError = error.message;
    broadcastDashboard();
    throw error;
  }
}

function px4FailureSnapshot(droneEntry, available = false, session = null, error = null) {
  return { model: droneEntry.model, available, session, commands: { ...droneEntry.commands }, error };
}

async function sendPx4FailureCommand(droneEntry, sensor, state) {
  if (droneEntry.status === 'starting' || droneEntry.status === 'stopping') {
    throw new Error(`Drone ${droneEntry.model} is still ${droneEntry.status}.`);
  }
  const command = `failure ${sensor} ${state}`;
  console.log(`Sending PX4 failure command via TCP: ${command}`);
  await runTcpCommand(command);
  droneEntry.commands[sensor] = state;
  return { session: 'px4-container', command };
}

function sendJson(res, statusCode, payload) {
  res.writeHead(statusCode, { 'content-type': 'application/json', 'cache-control': 'no-store' });
  res.end(JSON.stringify(payload));
}

function decodePathSegment(segment) {
  try {
    return decodeURIComponent(segment);
  } catch {
    return null;
  }
}

async function sendToGazebo(user, position) {
  // Avoid issuing set_pose for an entity that has never been created in this process.
  // If it already exists from before a Node restart, duplicate creation fails and we
  // fall back to moving that existing entity.
  let createError;
  if (!user.markerCreated) {
    try {
      if (await createMarker(user.markerName, position)) {
        user.markerCreated = true;
        return;
      }
      createError = new Error('create returned false');
    } catch (error) {
      createError = error;
    }
  }

  try {
    if (await setMarkerPose(user.markerName, position)) {
      user.markerCreated = true;
      return;
    }
  } catch (error) {
    if (!createError) createError = error;
  }

  user.markerCreated = false;
  throw new Error(`Gazebo could not create or move ${user.markerName}. create: ${createError?.message || 'not attempted'}; set_pose: entity was not found or update failed`);
}

function queueGazeboUpdate(user, position) {
  const update = gazeboQueue.then(() => sendToGazebo(user, position));
  gazeboQueue = update.catch(() => {});
  return update;
}

function queueMarkerRemoval(user) {
  const removal = gazeboQueue.then(async () => {
    // Try even when this process did not create it: a marker may have survived a restart.
    await deleteMarker(user.markerName);
    user.markerCreated = false;
    console.log(`Removed ${user.markerName} from Gazebo.`);
  });
  gazeboQueue = removal.catch((error) => {
    console.error(`Could not remove ${user.markerName} from Gazebo: ${error.message}`);
  });
  return removal;
}

const handler = (req, res) => {
  const url = new URL(req.url || '/', 'http://localhost');
  const failureStatusRequest = /^\/api\/drones\/([^/]+)\/failure\/status$/.exec(url.pathname);
  if (failureStatusRequest) {
    if (req.method !== 'GET') return sendJson(res, 405, { error: 'Method not allowed' });
    const model = decodePathSegment(failureStatusRequest[1]);
    if (!model) return sendJson(res, 400, { error: 'Invalid drone model.' });
    const droneEntry = drones.get(model);
    if (!droneEntry) return sendJson(res, 404, { error: `Drone ${model} is not registered.` });
    void resolveDroneSession(droneEntry).then((session) => {
      const available = droneEntry.px4ShellReady !== false && droneEntry.status !== 'starting' && droneEntry.status !== 'stopping';
      sendJson(res, 200, px4FailureSnapshot(droneEntry, available, session));
    }).catch((error) => {
      sendJson(res, 200, px4FailureSnapshot(droneEntry, false, null, error.message));
    });
    return;
  }
  const failureRequest = /^\/api\/drones\/([^/]+)\/failure\/(gyro|gps)\/(off|ok)$/.exec(url.pathname);
  if (failureRequest) {
    if (req.method !== 'POST') return sendJson(res, 405, { error: 'Method not allowed' });
    const [, encodedModel, sensor, state] = failureRequest;
    const model = decodePathSegment(encodedModel);
    if (!model) return sendJson(res, 400, { error: 'Invalid drone model.' });
    const droneEntry = drones.get(model);
    if (!droneEntry) return sendJson(res, 404, { error: `Drone ${model} is not registered.` });
    const operation = px4Operation.then(async () => {
      const { session, command } = await sendPx4FailureCommand(droneEntry, sensor, state);
      return {
        message: `Sent "${command}" to PX4 session ${session}.`,
        ...px4FailureSnapshot(droneEntry, true, session),
      };
    });
    px4Operation = operation.catch(() => {});
    void operation.then((result) => sendJson(res, 200, result)).catch((error) => {
      console.error(`PX4 failure command failed: ${error.message}`);
      sendJson(res, 503, { error: error.message, ...px4FailureSnapshot(droneEntry, false, null, error.message) });
    });
    return;
  }
  if (url.pathname === '/api/drones/status') {
    if (req.method !== 'GET') return sendJson(res, 405, { error: 'Method not allowed' });
    void Promise.all([...drones.values()].map(async (droneEntry) => {
      try {
        await resolveDroneSession(droneEntry);
      } catch {
        droneEntry.session = null;
      }
    })).then(() => sendJson(res, 200, droneControlSnapshot()));
    return;
  }
  if (url.pathname === '/api/drones') {
    if (req.method !== 'POST') return sendJson(res, 405, { error: 'Method not allowed' });
    const operation = Promise.all([droneOperation, px4Operation]).then(async () => {
      const entry = await createDrone();
      return { message: `Started ${entry.model} in PX4 session ${entry.session}; waiting for Gazebo and PX4 startup.`, ...droneControlSnapshot() };
    });
    droneOperation = operation.catch(() => {});
    px4Operation = operation.catch(() => {});
    void operation.then((result) => sendJson(res, 200, result)).catch((error) => {
      console.error(`Drone creation failed: ${error.message}`);
      sendJson(res, 500, { error: error.message, ...droneControlSnapshot() });
    });
    return;
  }
  const deleteRequest = /^\/api\/drones\/([^/]+)$/.exec(url.pathname);
  if (deleteRequest) {
    if (req.method !== 'DELETE') return sendJson(res, 405, { error: 'Method not allowed' });
    const model = decodePathSegment(deleteRequest[1]);
    if (!model) return sendJson(res, 400, { error: 'Invalid drone model.' });
    const operation = Promise.all([droneOperation, px4Operation]).then(async () => {
      const deleted = await deleteDrone(model);
      return { message: `Deleted ${deleted.model} and its PX4 shell in session ${deleted.session}.`, ...droneControlSnapshot() };
    });
    droneOperation = operation.catch(() => {});
    px4Operation = operation.catch(() => {});
    void operation.then((result) => sendJson(res, 200, result)).catch((error) => {
      console.error(`Drone deletion failed: ${error.message}`);
      sendJson(res, 500, { error: error.message, ...droneControlSnapshot() });
    });
    return;
  }
  if (req.url === '/video.mjpg') {
    res.writeHead(200, {
      'content-type': 'multipart/x-mixed-replace; boundary=frame',
      'cache-control': 'no-store, no-cache, must-revalidate, private',
      connection: 'close',
    });
    videoClients.add(res);
    if (latestVideoFrame) sendVideoFrame(res, latestVideoFrame);
    res.on('close', () => videoClients.delete(res));
    return;
  }
  if (req.url === '/terrain_map.png') {
    res.writeHead(200, { 'content-type': 'image/png', 'cache-control': 'public, max-age=3600' });
    void readFile(path.join(here, 'public', 'terrain_map.png')).then((image) => res.end(image)).catch((error) => {
      console.error(`Could not read terrain map image: ${error.message}`);
      if (!res.headersSent) res.writeHead(404);
      res.end('Map image unavailable');
    });
    return;
  }
  if (req.url === '/health') {
    res.writeHead(200, { 'content-type': 'application/json' });
    const dashboard = dashboardMessage();
    const usersSnapshot = Object.values(dashboard.users);
    res.end(JSON.stringify({
      ok: true,
      world: config.world,
      latest,
      drones: [...drones.values()].map(({ model, pose }) => ({ model, ...pose })),
      users: usersSnapshot,
      activeUsers: usersSnapshot.filter((user) => user.online).length,
      markerCount: usersSnapshot.filter((user) => user.markerCreated).length,
      video: Date.now() - videoFrameAt < 3000,
      droneControl: droneControlSnapshot(),
    }));
    return;
  }
  if (req.url !== '/' && req.url !== '/index.html') {
    res.writeHead(404);
    res.end('Not found');
    return;
  }
  res.writeHead(200, { 'content-type': 'text/html; charset=utf-8', 'cache-control': 'no-store' });
  void readFile(path.join(here, 'public', 'index.html')).then((page) => res.end(page)).catch((error) => {
    console.error(`Could not read UI page: ${error.message}`);
    if (!res.headersSent) res.writeHead(500);
    res.end('UI unavailable');
  });
};
let server;
if (process.env.SSL_KEY_PATH && process.env.SSL_CERT_PATH) {
  const [key, cert] = await Promise.all([readFile(process.env.SSL_KEY_PATH), readFile(process.env.SSL_CERT_PATH)]);
  server = https.createServer({ key, cert }, handler);
} else {
  server = http.createServer(handler);
}
const wss = new WebSocketServer({ server });

wss.on('connection', (socket) => {
  socket.userId = null;
  socket.send(JSON.stringify({ type: 'status', connected: true, world: config.world }));
  socket.send(JSON.stringify(dashboardMessage()));
  socket.on('message', async (raw) => {
    try {
      const data = JSON.parse(raw.toString());
      if (data.type !== 'location') return;
      const latitude = Number(data.latitude);
      const longitude = Number(data.longitude);
      if (!Number.isFinite(latitude) || !Number.isFinite(longitude) || Math.abs(latitude) > 90 || Math.abs(longitude) > 180) throw new Error('Invalid latitude or longitude');
      const requestedId = data.userId === undefined ? socket.userId : String(data.userId);
      if (requestedId && !/^[A-Za-z0-9_-]{8,64}$/.test(requestedId)) throw new Error('Invalid user id');
      if (socket.userId && requestedId && socket.userId !== requestedId) throw new Error('A connection cannot change its user id');
      const userId = socket.userId || requestedId || randomUUID().replaceAll('-', '');
      let user = users.get(userId);
      if (!user) {
        const safeId = userId.replace(/[^A-Za-z0-9_-]/g, '').slice(0, 48);
        const name = userNames.get(userId) || `Phone ${nextPhoneNumber++}`;
        userNames.set(userId, name);
        user = {
          id: userId,
          name,
          markerName: `${markerPrefix}_${safeId}`,
          markerCreated: false,
          position: null,
          heading: 0,
          socket: null,
        };
        users.set(userId, user);
      }
      socket.userId = userId;
      user.socket = socket;
      const altitude = Number(data.altitude);
      const rosFrameId = `${config.frameId}_${userId.slice(0, 12)}`;
      publishGpsFix(latitude, longitude, altitude, rosFrameId);
      const position = toWorldPosition(latitude, longitude);
      publishActorWaypoint(position);
      const suppliedHeading = data.heading === null || data.heading === undefined ? NaN : Number(data.heading);
      if (Number.isFinite(suppliedHeading) && suppliedHeading >= 0 && suppliedHeading <= 360) {
        user.heading = suppliedHeading;
      } else if (user.position) {
        const dx = position.x - user.position.x;
        const dy = position.y - user.position.y;
        if (Math.hypot(dx, dy) > 0.5) user.heading = (Math.atan2(dx, dy) * 180 / Math.PI + 360) % 360;
      }
      user.position = { ...position, id: user.id, name: user.name, heading: user.heading, accuracy: Number(data.accuracy) || null, updatedAt: new Date().toISOString() };
      latest = { ...user.position };
      await queueGazeboUpdate(user, position);
      broadcastDashboard();
    } catch (error) {
      console.error(`Failed to process phone location: ${error.message}`);
      socket.send(JSON.stringify({ type: 'error', message: error.message }));
    }
  });
  socket.on('close', () => {
    if (!socket.userId) return;
    const user = users.get(socket.userId);
    if (!user || user.socket !== socket) return;
    user.socket = null;
    users.delete(user.id);
    void queueMarkerRemoval(user);
    if (latest?.id === user.id) {
      latest = [...users.values()].map((entry) => entry.position).filter(Boolean)
        .sort((a, b) => Date.parse(b.updatedAt) - Date.parse(a.updatedAt))[0] || null;
    }
    broadcastDashboard();
  });
});

function broadcast(message) {
  const encoded = JSON.stringify(message);
  for (const client of wss.clients) if (client.readyState === 1) client.send(encoded);
}

function dashboardMessage() {
  const southWest = toWorldPosition(config.mapSouthWestLat, config.mapSouthWestLon);
  const droneList = [...drones.values()].map(({ model, instance, pose, commands, session, status, mavlinkStatus, mavlinkLocalPort, statusError, px4ShellReady }) => ({
    model,
    instance,
    pose,
    px4Available: Boolean(status !== 'starting' && status !== 'stopping'),
    commands,
    status,
    mavlinkStatus,
    mavlinkLocalPort,
    statusError,
  }));
  const userViews = Object.fromEntries([...users].map(([id, user]) => {
    return [id, {
      ...user.position,
      id,
      name: user.name,
      online: Boolean(user.socket && user.socket.readyState === 1),
      markerCreated: user.markerCreated,
    }];
  }));
  return {
    type: 'dashboard',
    users: userViews,
    drones: droneList,
    droneControl: droneControlSnapshot(),
    mapBounds: { minX: southWest.x, minY: southWest.y, width: config.mapWidth, height: config.mapHeight },
    video: Date.now() - videoFrameAt < 3000,
  };
}

function broadcastDashboard() {
  broadcast(dashboardMessage());
}

function sendVideoFrame(response, frame) {
  if (response.destroyed) {
    videoClients.delete(response);
    return;
  }
  response.write(`--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ${frame.length}\r\n\r\n`);
  response.write(frame);
  response.write('\r\n');
}

function handleJpegOutput(chunk) {
  handleJpegOutput.buffer = Buffer.concat([handleJpegOutput.buffer || Buffer.alloc(0), chunk]);
  while (handleJpegOutput.buffer.length > 2) {
    const start = handleJpegOutput.buffer.indexOf(Buffer.from([0xff, 0xd8]));
    if (start < 0) {
      handleJpegOutput.buffer = handleJpegOutput.buffer.subarray(Math.max(0, handleJpegOutput.buffer.length - 1));
      return;
    }
    const end = handleJpegOutput.buffer.indexOf(Buffer.from([0xff, 0xd9]), start + 2);
    if (end < 0) {
      if (start > 0) handleJpegOutput.buffer = handleJpegOutput.buffer.subarray(start);
      return;
    }
    const frame = Buffer.from(handleJpegOutput.buffer.subarray(start, end + 2));
    handleJpegOutput.buffer = handleJpegOutput.buffer.subarray(end + 2);
    latestVideoFrame = frame;
    videoFrameAt = Date.now();
    for (const client of videoClients) sendVideoFrame(client, frame);
  }
}

function startVideoRelay() {
  if (process.env.VIDEO_ENABLED === 'false') return;
  const gstArgs = [
    '-q', 'udpsrc', `port=${config.videoPort}`, 'address=0.0.0.0',
    'caps=application/x-rtp,media=video,encoding-name=H264,payload=96,clock-rate=90000',
    '!', 'tee', 'name=rtp',
  ];
  if (config.videoForwardTargets.length) {
    gstArgs.push('rtp.', '!', 'queue', '!', 'multiudpsink', `clients=${config.videoForwardTargets.join(',')}`, 'sync=false', 'async=false');
  }
  gstArgs.push(
    'rtp.', '!', 'queue',
    '!', 'rtpjitterbuffer', 'latency=50', 'drop-on-latency=true',
    '!', 'rtph264depay', '!', 'h264parse', '!', 'avdec_h264',
    '!', 'videoconvert', '!', 'videoscale', '!', 'video/x-raw,width=960,height=720',
    '!', 'jpegenc', 'quality=80', '!', 'fdsink', 'fd=1', 'sync=false',
  );
  videoProcess = spawn(process.env.GST_LAUNCH || 'gst-launch-1.0', gstArgs, { stdio: ['ignore', 'pipe', 'pipe'] });
  videoProcess.stdout.on('data', handleJpegOutput);
  videoProcess.stderr.setEncoding('utf8').on('data', (chunk) => {
    if (chunk.trim()) console.error(`Video relay: ${chunk.trim()}`);
  });
  videoProcess.once('error', (error) => console.error(`Could not start GStreamer video relay: ${error.message}`));
  videoProcess.once('close', (code, signal) => {
    console.warn(`GStreamer video relay stopped (code ${code ?? 'none'}, signal ${signal ?? 'none'})`);
    videoProcess = null;
  });
}

function readDronePose(model) {
  return new Promise((resolve, reject) => {
    const child = spawn(process.env.GZ_CMD || 'gz', ['model', '-m', model, '--pose'], { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => {
      if (code !== 0) return reject(new Error(stderr.trim() || `gz model exited with code ${code}`));
      const pose = stdout.match(/Pose\s*\[\s*XYZ\s*\(m\)\s*\]\s*\[\s*RPY\s*\(rad\)\s*\]\s*:\s*\[\s*(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s*\]\s*\[\s*(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s*\]/i);
      if (!pose) return reject(new Error(`Could not parse pose for Gazebo model ${model}. Output: ${stdout.trim().slice(-500) || '(empty)'}`));
      const yaw = Number(pose[6]);
      resolve({ x: Number(pose[1]), y: Number(pose[2]), z: Number(pose[3]), heading: (90 - yaw * 180 / Math.PI + 360) % 360, updatedAt: new Date().toISOString() });
    });
  });
}

let dronePollRunning = false;
async function pollDronePose() {
  if (dronePollRunning) return;
  dronePollRunning = true;
  try {
    await Promise.all([...drones.values()].filter((entry) => entry.status !== 'stopping').map(async (droneEntry) => {
      try {
        droneEntry.pose = await readDronePose(droneEntry.model);
      } catch (error) {
        if (droneEntry.pose && Date.now() - Date.parse(droneEntry.pose.updatedAt) > 5000) droneEntry.pose = null;
        if (!droneEntry.warned) {
          console.warn(`Waiting for Gazebo drone model ${droneEntry.model}: ${error.message}`);
          droneEntry.warned = true;
        }
      }
    }));
  } finally {
    dronePollRunning = false;
    broadcastDashboard();
  }
}

const protocol = process.env.SSL_KEY_PATH && process.env.SSL_CERT_PATH ? 'https' : 'http';
try {
  await discoverExistingDrones();
} catch (error) {
  console.warn(`Could not discover existing Gazebo drones: ${error.message}`);
}
server.listen(config.port, '0.0.0.0', () => console.log(`Oulu location emitter listening on ${protocol}://0.0.0.0:${config.port} (world: ${config.world})`));
startVideoRelay();
void pollDronePose();
const dronePollTimer = setInterval(() => { void pollDronePose(); }, config.dronePollMs);

let shuttingDown = false;
async function shutdown(signal) {
  if (shuttingDown) return;
  shuttingDown = true;
  console.log(`\nReceived ${signal}; stopping Oulu location emitter...`);

  for (const client of wss.clients) client.terminate();
  clearInterval(dronePollTimer);
  for (const client of videoClients) client.end();
  videoClients.clear();
  if (videoProcess) videoProcess.kill('SIGTERM');
  try {
    await droneOperation;
    await px4Operation;
    await Promise.all(droneBackgroundOperations);
  } catch (error) {
    console.error(`Drone control operation did not finish during shutdown: ${error.message}`);
  }
  await new Promise((resolve) => wss.close(resolve));
  if (server.listening) {
    await new Promise((resolve) => server.close(resolve));
  }
  try {
    rclnodejs.shutdown();
  } catch (error) {
    console.error(`ROS 2 shutdown warning: ${error.message}`);
  }
}

process.once('SIGINT', () => { void shutdown('SIGINT'); });
process.once('SIGTERM', () => { void shutdown('SIGTERM'); });
