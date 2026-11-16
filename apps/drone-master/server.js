import http from 'node:http';
import https from 'node:https';
import { spawn } from 'node:child_process';
import { randomUUID } from 'node:crypto';
import { WebSocketServer } from 'ws';
import { readFile, readdir } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const here = path.dirname(fileURLToPath(import.meta.url));

const config = {
  port: Number(process.env.PORT || 8081),
  sslKeyPath: process.env.SSL_KEY_PATH || '',
  sslCertPath: process.env.SSL_CERT_PATH || '',
  world: process.env.GZ_WORLD || 'default',
  // Map bounds in Gazebo world coordinates (meters). Used to project
  // Gazebo (x, y) positions onto the 2D map image.
  mapMinX: Number(process.env.MAP_MIN_X || 0),
  mapMinY: Number(process.env.MAP_MIN_Y || 0),
  mapMaxX: Number(process.env.MAP_MAX_X || 1650),
  mapMaxY: Number(process.env.MAP_MAX_Y || 1250),
  px4Directory: process.env.PX4_DIR || '/opt/PX4-Autopilot',
  logDir: process.env.LOG_DIR || '/var/log/oulu-simulation',
  dronePollMs: Number(process.env.DRONE_POLL_MS || 1000),
  qgcHost: process.env.QGC_HOST || '127.0.0.1',
  Image: process.env.DRONE_IMAGE || 'simulator-drone',
};

// Full path to the gz CLI inside the gazebo container
const GZ_BIN = '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz';

// ---------------------------------------------------------------------------
// Spawnable drone models (PX4 Gazebo models that work with PX4 SITL).
// ---------------------------------------------------------------------------
const spawnableDroneModels = [
  'x500',
  'x500_base',
  'x500_depth',
  'x500_flow',
  'x500_gimbal',
  'x500_lidar_2d',
  'x500_lidar_down',
  'x500_lidar_front',
  'x500_mono_cam',
  'x500_mono_cam_down',
  'x500_vision',
];

// ---------------------------------------------------------------------------
// Clickable spawn spots on the map (Gazebo world coordinates, meters).
// ---------------------------------------------------------------------------
const mapSpots = [
  { id: 'north-west', label: 'North-West Corner', x: 5, y: 20, z: 30 },
  { id: 'north-east', label: 'North-East Corner', x: 3, y: 1090, z: 6 },
  { id: 'south-east', label: 'South-East Corner', x: 1596, y: 1184, z: 11 },
  { id: 'bridge-center', label: 'Bridge Center', x: 841.0350, y: 320.3300, z: 2.5 },
];

// ---------------------------------------------------------------------------
// In-memory drone registry.
// ---------------------------------------------------------------------------
const drones = new Map(); // model -> droneEntry
let nextDroneInstance = 0;
const droneOperations = new Map(); // droneId -> Promise (in-flight spawn/command)
const ptyBridges = new Map(); // droneId -> PtyBridge instance
let gazeboDroneCountCache = 0;

const users = new Set(); // WebSocket clients for dashboard broadcast

// ---------------------------------------------------------------------------
// Docker / PTY helpers
// ---------------------------------------------------------------------------

function runDocker(args) {
  return new Promise((resolve, reject) => {
    const child = spawn('docker', args, { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => code === 0
      ? resolve(stdout.trim())
      : reject(new Error(stderr.trim() || `docker exited with code ${code}`)));
  });
}

async function containerExists(name) {
  try {
    await runDocker(['inspect', '--type=container', name]);
    return true;
  } catch {
    return false;
  }
}

async function stopAndRemoveContainer(name) {
  try {
    await runDocker(['stop', '-t', '5', name]);
  } catch {
    // Already stopped or not running.
  }
  try {
    await runDocker(['rm', '-f', name]);
  } catch {
    // Already removed.
  }
}

/**
 * PTY/shell bridge to a PX4 container.
 *
 * Spawns `docker exec -t <container> tail -f <logFile>` so we get a PTY
 * stream of PX4's console output. Lines are emitted via the `line` event.
 * We detect the "PX4 ready for takeoff" line to know when PX4 + QGC are up.
 */
class PtyBridge {
  constructor(containerName, logFile) {
    this.containerName = containerName;
    this.logFile = logFile;
    this.process = null;
    this.buffer = '';
    this.readyResolver = null;
    this.readyPromise = new Promise((resolve) => { this.readyResolver = resolve; });
    this.lineListeners = [];
    this.ended = false;
  }

  start() {
    this.process = spawn('docker', [
      'exec', '-t', this.containerName,
      'tail', '-f', this.logFile,
    ], { stdio: ['pipe', 'pipe', 'pipe'] });

    this.process.stdout.on('data', (chunk) => {
      const text = chunk.toString();
      this.buffer += text;
      const lines = this.buffer.split('\n');
      this.buffer = lines.pop(); // keep the incomplete tail
      for (const line of lines) {
        this.handleLine(line);
      }
    });

    this.process.stderr.on('data', () => { /* ignore */ });

    this.process.on('close', () => {
      this.ended = true;
      this.process = null;
    });

    this.process.on('error', () => {
      this.ended = true;
    });
  }

  handleLine(line) {
    for (const listener of this.lineListeners) {
      try { listener(line); } catch { /* ignore */ }
    }
    if (this.readyResolver && /PX4 ready for takeoff/i.test(line)) {
      this.readyResolver();
      this.readyResolver = null;
    }
  }

  onLine(listener) {
    this.lineListeners.push(listener);
  }

  /**
   * Waits until PX4 prints "PX4 ready for takeoff" (i.e. PX4 SITL is up and
   * MAVLink is connected to QGroundControl).
   */
  waitForReady(timeoutMs = 180000) {
    if (!this.readyResolver) return Promise.resolve();
    const timeout = new Promise((_, reject) => {
      setTimeout(() => reject(new Error('Timed out waiting for PX4 to become ready for takeoff')), timeoutMs);
    });
    return Promise.race([this.readyPromise, timeout]);
  }

  stop() {
    if (this.process) {
      try { this.process.stdin.end(); } catch { /* ignore */ }
      try { this.process.kill('SIGTERM'); } catch { /* ignore */ }
      this.process = null;
    }
  }
}

/**
 * Send a single command line into the PX4 shell via the container's command FIFO.
 * entrypoint-px4.sh creates /tmp/px4_cmd_in and PX4 reads from it.
 */
async function sendPx4Command(containerName, command) {
  const safe = String(command).replaceAll("'", "'\\''");
  await runDocker(['exec', containerName, 'sh', '-c', `echo '${safe}' > /tmp/px4_cmd_in`]);
}

/**
 * Start a PX4 SITL container for a drone at a given Gazebo pose.
 */



function checkDroneContainers() {
}

async function startPx4Container(instance, model, x, y, z, droneId) {
  const containerName = `simulator-drone-${instance}`;
  const pose = `${x},${y},${z},0,0,0`;

  console.log(`[startPx4Container] Starting container ${containerName} for ${droneId} at pose ${pose}`);
  console.log(`[startPx4Container]   model=${model}, gazeboModelName=${model}_${instance}, QGC_HOST=${config.qgcHost}`);
  console.log(`[startPx4Container]   VIDEO_INPUT_PORT=${5600 + instance * 10}, VIDEO_OUTPUT_PORT=${5601 + instance * 10}, TCP_COMMAND_PORT=${9999 + instance * 10}, MAVLINK_LOCAL_PORT=${18571 + instance * 10}, MAVLINK_REMOTE_PORT=${14550 + instance * 10}, MAV_SYS_ID=${instance + 1}`);

  if (await containerExists(containerName)) {
    console.log(`[startPx4Container] Container ${containerName} already exists, removing it first`);
    await stopAndRemoveContainer(containerName);
  }

  const gazeboModelName = `${model}_${instance}`;

  // Assign unique ports per drone instance to avoid conflicts on host network
  // Each drone gets 10 ports of separation
  const videoInputPort = 5600 + instance * 10;
  const videoOutputPort = 5601 + instance * 10;
  const tcpCommandPort = 9999 + instance * 10;
  const mavlinkLocalPort = 18571 + instance * 10;

  // MAV_SYS_ID must be unique per drone on the MAVLink network (1-250).
  // instance+1 mirrors PX4's own convention and avoids ID 0 (broadcast).
  const mavSysId = instance + 1;

  await runDocker([
    'run', '-d',
    '--entrypoint', '/opt/simulator/apps/drone/entrypoint.sh',
    '--name', containerName,
    '--network', 'host',
    '-e', `CRASH_MONITOR_ENABLED=${false}`,
    '-e', `DRONE_NAME=${droneId}`,
    '-e', `DRONE_MODEL=${model}`,
    '-e', `DRONE_INSTANCE=${instance}`,
    '-e', `MAV_SYS_ID=${mavSysId}`,
    '-e', `PX4_GZ_MODEL_POSE=${pose}`,
    '-e', `PX4_GZ_MODEL=${model}`,
    '-e', `DRONE_GAZEBO_MODEL_NAME=${gazeboModelName}`,
    '-e', `VIDEO_INPUT_PORT=${videoInputPort}`,
    '-e', `VIDEO_OUTPUT_PORT=${videoOutputPort}`,
    '-e', `TCP_COMMAND_PORT=${tcpCommandPort}`,
    '-e', `MAVLINK_LOCAL_PORT=${mavlinkLocalPort}`,
    '-e', `QGC_HOST=${config.qgcHost}`,
    config.Image,
  ]);

  console.log(`[startPx4Container] Docker container ${containerName} created and started`);
  return containerName;
}

/**
 * Read a drone's current pose from Gazebo using the gz CLI.
 */
function readDronePose(droneId) {
  console.log(`[readDronePose] Querying Gazebo for model ${droneId} pose...`);
  return new Promise((resolve, reject) => {
    const child = spawn('docker', [
      'exec', 'simulator-gazebo-1',
      'bash', '-c',
      'source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh && ' +
      'export LD_LIBRARY_PATH=/opt/ros/jazzy/opt/gz_sim_vendor/lib:/opt/ros/jazzy/opt/gz_transport_vendor/lib:/opt/ros/jazzy/opt/gz_msgs_vendor/lib:/opt/ros/jazzy/opt/gz_gui_vendor/lib:${LD_LIBRARY_PATH:-} && ' +
      GZ_BIN + ' model -m ' + droneId + ' --pose',
    ], { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => {
      if (code !== 0) {
        console.error(`[readDronePose] gz model ${droneId} exited with code ${code}: ${stderr.trim()}`);
        return reject(new Error(stderr.trim() || `gz model exited with code ${code}`));
      }
      const pose = stdout.match(/Pose\s*\[\s*XYZ\s*\(m\)\s*\]\s*\[\s*RPY\s*\(rad\)\s*\]\s*:\s*\[\s*(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s*\]\s*\[\s*(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s+(-?[\d.eE+]+)\s*\]/i);
      if (!pose) {
        console.error(`[readDronePose] Could not parse pose for ${droneId}. Output: ${stdout.trim().slice(-500) || '(empty)'}`);
        return reject(new Error(`Could not parse pose for Gazebo model ${droneId}. Output: ${stdout.trim().slice(-500) || '(empty)'}`));
      }
      const yaw = Number(pose[6]);
      console.log(`[readDronePose] Model ${droneId}: x=${Number(pose[1])}, y=${Number(pose[2])}, z=${Number(pose[3])}, heading=${(90 - yaw * 180 / Math.PI + 360) % 360}`);
      resolve({
        x: Number(pose[1]),
        y: Number(pose[2]),
        z: Number(pose[3]),
        heading: (90 - yaw * 180 / Math.PI + 360) % 360,
        updatedAt: new Date().toISOString(),
      });
    });
  });
}

/**
 * Polls Gazebo until the drone model reports a pose, up to a deadline.
 * This is the readiness signal: PX4 SITL is connected to Gazebo and the
 * drone exists in the simulation world.
 */
async function waitForDronePose(droneId, deadlineMs) {
  const deadline = Date.now() + deadlineMs;
  let lastError;
  while (Date.now() < deadline) {
    try {
      return await readDronePose(droneId);
    } catch (error) {
      lastError = error;
      await new Promise((resolve) => setTimeout(resolve, 500));
    }
  }
  throw new Error(`Gazebo did not report drone ${droneId} within ${deadlineMs / 1000} seconds${lastError ? `: ${lastError.message}` : ''}.`);
}

/**
 * Waits for PX4 to print "ready for takeoff" in its PTY output log.
 * This confirms PX4 SITL has booted and is connected to QGroundControl.
 */
async function waitForPx4Ready(containerName, droneId, deadlineMs) {
  const logFile = `/var/log/oulu-simulation/px4_${droneId}.log`;
  const deadline = Date.now() + deadlineMs;
  let lastError;
  let loggedWaiting = false;
  while (Date.now() < deadline) {
    try {
      const content = await runDocker(['exec', containerName, 'cat', logFile]);
      if (/ready for takeoff/i.test(content)) {
        console.log(`[waitForPx4Ready] ${droneId}: PX4 ready for takeoff detected in ${containerName}:${logFile}`);
        return;
      }
      if (!loggedWaiting && Date.now() > deadline - 120000) {
        console.log(`[waitForPx4Ready] ${droneId}: Still waiting for PX4 ready... (${Math.floor((deadline - Date.now()) / 1000)}s remaining)`);
        loggedWaiting = true;
      }
    } catch (error) {
      lastError = error;
    }
    await new Promise((resolve) => setTimeout(resolve, 500));
  }
  throw new Error(`PX4 did not become ready for takeoff within ${deadlineMs / 1000} seconds${lastError ? `: ${lastError.message}` : ''}.`);
}

// ---------------------------------------------------------------------------
// Drone lifecycle
// ---------------------------------------------------------------------------

function droneEntrySnapshot(entry) {
  return {
    model: entry.model,
    instance: entry.instance,
    droneId: entry.droneId,
    pose: entry.pose,
    status: entry.status,
    statusError: entry.statusError,
    containerName: entry.containerName,
    px4Ready: entry.px4Ready,
    lastCommand: entry.lastCommand,
    commandStatus: entry.commandStatus,
  };
}

function droneControlSnapshot() {
  const list = [...drones.values()].map(droneEntrySnapshot);
  return { available: list.some((e) => Boolean(e.pose)), drones: list };
}

async function spawnDrone(spotId, model) {
  console.log(`[spawnDrone] REQUEST: spotId=${spotId}, model=${model}`);

  const spot = mapSpots.find((s) => s.id === spotId);
  if (!spot) throw new Error(`Unknown map spot "${spotId}".`);
  if (!spawnableDroneModels.includes(model)) throw new Error(`Drone model "${model}" is not spawnable.`);

  const instance = nextDroneInstance++;
  const droneId = `${model}_${instance}`;
  console.log(`[spawnDrone] Assigned instance=${instance}, droneId=${droneId}`);

  if (drones.has(droneId)) throw new Error(`Drone ${droneId} already exists. Use a different model.`);

  const entry = {
    model,
    instance,
    droneId,
    pose: null,
    status: 'spawning',
    statusError: null,
    containerName: null,
    px4Ready: false,
    lastCommand: null,
    commandStatus: null,
    videoStatusPort: 6600 + instance,
  };
  drones.set(droneId, entry);
  console.log(`[spawnDrone] Registered drone ${droneId} in memory, status=spawning`);
  broadcastDashboard();

  const operation = (async () => {
    console.log(`[spawnDrone] Calling startPx4Container for ${droneId} at spot (${spot.x},${spot.y},${spot.z})`);
    const containerName = await startPx4Container(instance, model, spot.x, spot.y, spot.z, droneId);
    entry.containerName = containerName;
    console.log(`[spawnDrone] Container ${containerName} started for ${droneId}`);
    entry.status = 'starting';
    broadcastDashboard();

    const bridge = new PtyBridge(containerName, `${config.logDir}/px4_${droneId}.log`);
    bridge.onLine((line) => {
      entry.lastLine = line;
      broadcastDashboard();
    });
    ptyBridges.set(droneId, bridge);
    bridge.start();
    console.log(`[spawnDrone] PTY bridge started for ${droneId}, watching ${config.logDir}/px4.log`);

    try {
      // Wait for Gazebo to report the drone's pose — that confirms PX4 SITL
      // has booted, connected to Gazebo, and spawned the drone in the world.
      console.log(`[spawnDrone] Waiting for Gazebo pose for ${droneId}...`);
      entry.pose = await waitForDronePose(droneId, 180000);
      entry.px4Ready = true;
      entry.status = 'ready';
      console.log(`[spawnDrone] Gazebo pose for ${droneId}: x=${entry.pose.x}, y=${entry.pose.y}, z=${entry.pose.z}`);
      broadcastDashboard();
    } catch (error) {
      entry.status = 'error';
      entry.statusError = error.message;
      bridge.stop();
      ptyBridges.delete(droneId);
      broadcastDashboard();
      console.error(`[spawnDrone] ERROR for ${droneId}: ${error.message}`);
      throw error;
    }
  })();

  droneOperations.set(droneId, operation);
  try {
    await operation;
  } finally {
    droneOperations.delete(droneId);
  }

  console.log(`[spawnDrone] Spawn operation complete for ${droneId}, status=${entry.status}`);
  return droneEntrySnapshot(entry);
}

async function deleteDrone(model, instance = 0) {
  const droneId = `${model}_${instance}`;
  console.log(`[deleteDrone] Deleting ${droneId}`);
  const entry = [...drones.values()].find((e) => e.droneId === droneId);
  if (!entry) throw new Error(`Drone ${droneId} is not registered.`);
  entry.status = 'stopping';
  broadcastDashboard();

  const bridge = ptyBridges.get(droneId);
  if (bridge) bridge.stop();
  ptyBridges.delete(droneId);

  if (entry.containerName) {
    console.log(`[deleteDrone] Stopping and removing container ${entry.containerName}`);
    await stopAndRemoveContainer(entry.containerName);
  }

  try {
    await runGazeboRemove(droneId);
  } catch {
    // Ignore Gazebo removal errors; the container cleanup is what matters.
  }

  drones.delete(droneId);
  await refreshGazeboDroneCount();
  broadcastDashboard();
  console.log(`[deleteDrone] ${droneId} deleted successfully`);
  return { model, instance };
}

async function runGazeboRemove(model) {
  return new Promise((resolve, reject) => {
    const child = spawn('docker', [
      'exec', 'simulator-gazebo-1',
      'bash', '-c',
      'source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh && ' +
      GZ_BIN + ' model -m ' + model + ' --remove',
    ], { stdio: ['ignore', 'pipe', 'pipe'] });
    let stderr = '';
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => code === 0 ? resolve() : reject(new Error(stderr.trim() || `gz model --remove exited with code ${code}`)));
  });
}

/**
 * Reboot a drone: param save, kill PX4 container, start a new one at the same
 * pose so PX4 restores the saved parameters.
 */
async function rebootDrone(model, instance = 0) {
  const droneId = `${model}_${instance}`;
  console.log(`[rebootDrone] Rebooting ${droneId}`);
  const entry = [...drones.values()].find((e) => e.droneId === droneId);
  if (!entry) throw new Error(`Drone ${droneId} is not registered.`);
  if (entry.status === 'starting' || entry.status === 'stopping' || entry.status === 'rebooting') {
    throw new Error(`Drone ${droneId} is still ${entry.status}.`);
  }

  entry.status = 'rebooting';
  entry.lastCommand = 'param save';
  entry.commandStatus = 'running';
  broadcastDashboard();

  try {
    // 1. Save parameters
    console.log(`[rebootDrone] Sending 'param save' to ${droneId}`);
    await sendPx4Command(entry.containerName, 'param save');
    // Give PX4 a moment to write the param file
    await new Promise((resolve) => setTimeout(resolve, 2000));

    // 2. Stop and remove the old container
    const bridge = ptyBridges.get(entry.droneId);
    if (bridge) bridge.stop();
    ptyBridges.delete(entry.droneId);
    console.log(`[rebootDrone] Stopping and removing container ${entry.containerName}`);
    await stopAndRemoveContainer(entry.containerName);

    // 3. Start a new container at the same pose (PX4 restores params on boot)
    const { x, y, z } = entry.pose || { x: 5, y: 20, z: 30 };
    const containerName = await startPx4Container(entry.instance, model, x, y, z);
    entry.containerName = containerName;
    entry.status = 'starting';
    entry.px4Ready = false;
    entry.commandStatus = null;
    broadcastDashboard();

    const newBridge = new PtyBridge(containerName, `${config.logDir}/px4_${entry.droneId}.log`);
    newBridge.onLine((line) => {
      entry.lastLine = line;
      broadcastDashboard();
    });
    ptyBridges.set(entry.droneId, newBridge);
    newBridge.start();

    entry.pose = await waitForDronePose(droneId, 180000);
    entry.px4Ready = true;
    entry.status = 'ready';
    entry.commandStatus = 'ok';
    await refreshGazeboDroneCount();
    broadcastDashboard();
    console.log(`[rebootDrone] ${droneId} rebooted successfully`);
  } catch (error) {
    entry.status = 'error';
    entry.statusError = error.message;
    entry.commandStatus = 'failed';
    await refreshGazeboDroneCount();
    broadcastDashboard();
    console.error(`[rebootDrone] ERROR for ${droneId}: ${error.message}`);
    throw error;
  }
}

/**
 * Inject or clear a PX4 sensor failure via the PTY/FIFO bridge.
 * state: 'off' to disable (fail), 'ok' to enable (restore).
 */
async function setSensorFailure(model, instance, sensor, state) {
  const droneId = `${model}_${instance}`;
  console.log(`[setSensorFailure] ${droneId}: failure ${sensor} ${state}`);
  const entry = [...drones.values()].find((e) => e.droneId === droneId);
  if (!entry) throw new Error(`Drone ${droneId} is not registered.`);
  if (entry.status === 'starting' || entry.status === 'stopping' || entry.status === 'rebooting') {
    throw new Error(`Drone ${droneId} is still ${entry.status}.`);
  }

  entry.lastCommand = `failure ${sensor} ${state}`;
  entry.commandStatus = 'running';
  broadcastDashboard();

  try {
    console.log(`[setSensorFailure] Sending 'failure ${sensor} ${state}' to container ${entry.containerName}`);
    await sendPx4Command(entry.containerName, `failure ${sensor} ${state}`);
    entry.commandStatus = 'ok';
    broadcastDashboard();

    // Notify the video_text_overlay running inside this drone container
    if (entry.videoStatusPort) {
      try {
        await fetch(`http://127.0.0.1:${entry.videoStatusPort}/status`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            text: `${sensor.toUpperCase()}: ${state === 'off' ? 'FAIL' : 'OK'}`,
          }),
        });
      } catch {
        // Overlay not reachable; non-fatal
      }
    }
  } catch (error) {
    entry.commandStatus = 'failed';
    entry.statusError = error.message;
    broadcastDashboard();
    console.error(`[setSensorFailure] ERROR for ${droneId}: ${error.message}`);
    throw error;
  }
}

// ---------------------------------------------------------------------------
// Gazebo pose polling
// ---------------------------------------------------------------------------

/**
 * Queries Gazebo for all models currently in the world, filtered to
 * spawnable drone model names. Returns an array of { model, instance }.
 *
 * Implementation: lists running Docker containers matching PX4 drone
 * naming patterns, then extracts the model from each container's
 * PX4_GZ_MODEL env var or falls back to name parsing.
 */
async function getGazeboDrones() {
  try {
    const containerNames = [];

    // Find all running containers whose names start with 'oulu-' (drone-master spawned)
    try {
      const output = await runDocker(['ps', '--filter', 'name=oulu-', '--format', '{{.Names}}']);
      output.split(/\r?\n/).filter(Boolean).map((name) => name.trim()).forEach((name) => containerNames.push(name));
    } catch {
      // Ignore errors
    }

    // Find the initial px4 container from docker-compose
    try {
      const output = await runDocker(['ps', '--filter', 'name=simulator-px4-1', '--format', '{{.Names}}']);
      if (output.trim()) containerNames.push('simulator-px4-1');
    } catch {
      // Ignore errors
    }

    console.log(`[getGazeboDrones] Found ${containerNames.length} running PX4 container(s): ${containerNames.join(', ')}`);

    const dronesInGazebo = [];
    for (const name of containerNames) {
      let model = null;
      let instance = null;

      // Try to read PX4_GZ_MODEL env var from the container (most reliable)
      try {
        const envOutput = await runDocker(['exec', name, 'sh', '-c', 'echo ${PX4_GZ_MODEL:-}']);
        if (envOutput.trim()) {
          model = envOutput.trim();
        }
      } catch {
        // Ignore, fall back to name parsing
      }

      // Fall back to parsing container name: oulu-${model}-drone-${instance}
      if (!model) {
        if (name === 'simulator-px4-1') {
          model = 'x500_mono_cam';
        } else {
          const m = /^oulu-([^_]+(?:_[^_]+)*)-drone-\d+$/.exec(name);
          if (m) model = m[1];
        }
      }

      // Try to get instance number from container name suffix (oulu-x500_mono_cam-drone-0)
      const nameMatch = /-(\d+)$/.exec(name);
      if (nameMatch) instance = Number(nameMatch[1]);

      if (model && spawnableDroneModels.includes(model)) {
        dronesInGazebo.push({ model: model, instance: instance || 0 });
        console.log(`[getGazeboDrones] Identified drone: ${model}_${instance} (container: ${name})`);
      }
    }

    console.log(`[getGazeboDrones] Total drones in Gazebo: ${dronesInGazebo.length}`);
    return dronesInGazebo;
  } catch (error) {
    console.warn(`Could not list Gazebo drones: ${error.message}`);
    return [];
  }
}

let dronePollRunning = false;
async function pollDronePose() {
  if (dronePollRunning) return;
  dronePollRunning = true;
  try {
    await Promise.all([...drones.values()].filter((e) => e.status !== 'stopping').map(async (entry) => {
      try {
        entry.pose = await readDronePose(entry.droneId);
      } catch (error) {
        if (entry.pose && Date.now() - Date.parse(entry.pose.updatedAt) > 10000) {
          entry.pose = null;
        }
      }
    }));
  } finally {
    dronePollRunning = false;
    broadcastDashboard();
  }
}

async function refreshGazeboDroneCount() {
  try {
    const gazeboDrones = await getGazeboDrones();
    gazeboDroneCountCache = gazeboDrones.length;
  } catch {
    // Keep previous cache value on error
  }
}

const dronePollTimer = setInterval(() => { void pollDronePose(); }, config.dronePollMs);
const gazeboDroneCountTimer = setInterval(() => { void refreshGazeboDroneCount(); }, 5000);

// ---------------------------------------------------------------------------
// WebSocket broadcast
// ---------------------------------------------------------------------------

function broadcast(message) {
  const encoded = JSON.stringify(message);
  for (const client of users) {
    if (client.readyState === 1) client.send(encoded);
  }
}

function dashboardMessage() {
  return {
    type: 'dashboard',
    drones: droneControlSnapshot().drones,
    gazeboDrones: gazeboDroneCountCache,
    mapSpots: mapSpots.map((s) => ({
      id: s.id,
      label: s.label,
      x: s.x,
      y: s.y,
      z: s.z,
      // Project Gazebo (x, y) onto map percentage coordinates.
      mapX: ((s.x - config.mapMinX) / (config.mapMaxX - config.mapMinX)) * 100,
      mapY: 100 - ((s.y - config.mapMinY) / (config.mapMaxY - config.mapMinY)) * 100,
    })),
    mapBounds: {
      minX: config.mapMinX,
      minY: config.mapMinY,
      width: config.mapMaxX - config.mapMinX,
      height: config.mapMaxY - config.mapMinY,
    },
    spawnableModels: spawnableDroneModels,
    activeOperations: droneOperations.size > 0,
  };
}

function broadcastDashboard() {
  broadcast(dashboardMessage());
}

// ---------------------------------------------------------------------------
// HTTP server
// ---------------------------------------------------------------------------

function sendJson(res, statusCode, payload) {
  res.writeHead(statusCode, { 'content-type': 'application/json', 'cache-control': 'no-store' });
  res.end(JSON.stringify(payload));
}

const handler = (req, res) => {
  const url = new URL(req.url || '/', 'http://localhost');

  // --- Drone spawning ---
  if (url.pathname === '/api/drones/spawn' && req.method === 'POST') {
    const operation = (async () => {
      let body = '';
      for await (const chunk of req) body += chunk;
      const payload = JSON.parse(body || '{}');
      console.log(`[HTTP] POST /api/drones/spawn: spotId=${payload.spotId}, model=${payload.model}`);
      return await spawnDrone(payload.spotId, payload.model);
    })();
    const droneId = 'spawn-' + randomUUID();
    droneOperations.set(droneId, operation);
    void operation
      .then((snapshot) => {
        console.log(`[HTTP] POST /api/drones/spawn: success for ${snapshot.droneId}`);
        sendJson(res, 200, { ...snapshot, message: `Spawning ${snapshot.model}…` });
      })
      .catch((error) => {
        console.error(`[HTTP] POST /api/drones/spawn: error: ${error.message}`);
        sendJson(res, 500, { error: error.message, ...droneControlSnapshot() });
      })
      .finally(() => droneOperations.delete(droneId));
    return;
  }

  // --- Drone deletion ---
  const deleteReq = /^\/api\/drones\/([^/]+)\/(\d+)$/.exec(url.pathname);
  if (deleteReq && req.method === 'DELETE') {
    const model = decodeURIComponent(deleteReq[1]);
    const instance = Number(deleteReq[2]);
    console.log(`[HTTP] DELETE /api/drones/${model}/${instance}`);
    const operation = deleteDrone(model, instance);
    void operation
      .then((result) => {
        console.log(`[HTTP] DELETE /api/drones/${model}/${instance}: success`);
        sendJson(res, 200, { ...result, ...droneControlSnapshot() });
      })
      .catch((error) => {
        console.error(`[HTTP] DELETE /api/drones/${model}/${instance}: error: ${error.message}`);
        sendJson(res, 500, { error: error.message, ...droneControlSnapshot() });
      });
    return;
  }

  // --- Drone status ---
  if (url.pathname === '/api/drones/status' && req.method === 'GET') {
    getGazeboDrones().then((gazeboDrones) => {
      sendJson(res, 200, {
        ...droneControlSnapshot(),
        gazeboDrones: gazeboDrones.length,
        gazeboDroneList: gazeboDrones,
      });
    }).catch((error) => {
      sendJson(res, 200, {
        ...droneControlSnapshot(),
        gazeboDrones: 0,
        gazeboDroneList: [],
      });
    });
    return;
  }

  // --- Drone reboot ---
  const rebootReq = /^\/api\/drones\/([^/]+)\/(\d+)\/reboot$/.exec(url.pathname);
  if (rebootReq && req.method === 'POST') {
    const model = decodeURIComponent(rebootReq[1]);
    const instance = Number(rebootReq[2]);
    console.log(`[HTTP] POST /api/drones/${model}/${instance}/reboot`);
    const operation = rebootDrone(model, instance);
    void operation
      .then(() => {
        console.log(`[HTTP] POST /api/drones/${model}/${instance}/reboot: success`);
        sendJson(res, 200, { message: `${model} rebooted`, ...droneControlSnapshot() });
      })
      .catch((error) => {
        console.error(`[HTTP] POST /api/drones/${model}/${instance}/reboot: error: ${error.message}`);
        sendJson(res, 500, { error: error.message, ...droneControlSnapshot() });
      });
    return;
  }

  // --- Sensor failure (gyro/gps) ---
  const failureReq = /^\/api\/drones\/([^/]+)\/(\d+)\/failure\/(gyro|gps)\/(off|ok)$/.exec(url.pathname);
  if (failureReq && req.method === 'POST') {
    const [, encodedModel, encodedInstance, sensor, state] = failureReq;
    const model = decodeURIComponent(encodedModel);
    const instance = Number(encodedInstance);
    console.log(`[HTTP] POST /api/drones/${model}/${instance}/failure/${sensor}/${state}`);
    const operation = setSensorFailure(model, instance, sensor, state);
    void operation
      .then(() => sendJson(res, 200, { message: `failure ${sensor} ${state} sent to ${model}`, ...droneControlSnapshot() }))
      .catch((error) => sendJson(res, 500, { error: error.message, ...droneControlSnapshot() }));
    return;
  }

  // --- Static assets ---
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
    getGazeboDrones().then((gazeboDrones) => {
      res.writeHead(200, { 'content-type': 'application/json' });
      res.end(JSON.stringify({
        ok: true,
        world: config.world,
        drones: [...drones.values()].map((e) => ({ model: e.model, ...e.pose })),
        gazeboDrones: gazeboDrones.length,
        gazeboDroneList: gazeboDrones,
        activeOperations: droneOperations.size > 0,
        droneControl: droneControlSnapshot(),
      }));
    }).catch((error) => {
      res.writeHead(200, { 'content-type': 'application/json' });
      res.end(JSON.stringify({
        ok: true,
        world: config.world,
        drones: [...drones.values()].map((e) => ({ model: e.model, ...e.pose })),
        gazeboDrones: 0,
        gazeboDroneList: [],
        activeOperations: droneOperations.size > 0,
        droneControl: droneControlSnapshot(),
      }));
    });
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

// ---------------------------------------------------------------------------
// HTTP / HTTPS server
// ---------------------------------------------------------------------------

let server;
let protocol = 'http';
if (config.sslKeyPath && config.sslCertPath) {
  const [key, cert] = await Promise.all([
    readFile(config.sslKeyPath),
    readFile(config.sslCertPath),
  ]);
  server = https.createServer({ key, cert }, handler);
  protocol = 'https';
} else {
  server = http.createServer(handler);
}
const wss = new WebSocketServer({ server });

wss.on('connection', (socket) => {
  users.add(socket);
  socket.send(JSON.stringify({ type: 'status', connected: true, world: config.world }));
  socket.send(JSON.stringify(dashboardMessage()));
  socket.on('close', () => users.delete(socket));
  socket.on('error', () => users.delete(socket));
});

// ---------------------------------------------------------------------------
// Startup
// ---------------------------------------------------------------------------

async function discoverExistingDrones() {
  const gazeboDrones = await getGazeboDrones();
  gazeboDroneCountCache = gazeboDrones.length;
  for (const { model, instance } of gazeboDrones) {
    const droneId = `${model}_${instance}`;
    if (drones.has(droneId)) continue;
    nextDroneInstance = Math.max(nextDroneInstance, instance + 1);
    drones.set(droneId, {
      model,
      instance,
      droneId,
      pose: null,
      status: 'ready',
      statusError: null,
      containerName: null,
      px4Ready: true,
      lastCommand: null,
      commandStatus: null,
    });
  }
  if (gazeboDrones.length > 0) {
    console.log(`[discoverExistingDrones] Discovered ${gazeboDrones.length} drone(s) already in Gazebo: ${gazeboDrones.map(d => `${d.model}_${d.instance}`).join(', ')}`);
    broadcastDashboard();
  } else {
    console.log('[discoverExistingDrones] No existing drones found in Gazebo');
  }
}

try {
  await discoverExistingDrones();
} catch (error) {
  console.warn(`Discovery warning: ${error.message}`);
}

server.listen(config.port, '0.0.0.0', () =>
  console.log(`Drone master listening on ${protocol}://0.0.0.0:${config.port} (world: ${config.world})`)
);

// Start pose polling
void pollDronePose();

// ---------------------------------------------------------------------------
// Graceful shutdown
// ---------------------------------------------------------------------------

let shuttingDown = false;
async function shutdown(signal) {
  if (shuttingDown) return;
  shuttingDown = true;
  console.log(`\nReceived ${signal}; shutting down drone master...`);

  clearInterval(dronePollTimer);

  for (const client of users) client.terminate();
  users.clear();

  for (const bridge of ptyBridges.values()) bridge.stop();
  ptyBridges.clear();

  try {
    await Promise.all(droneOperations.values());
  } catch (error) {
    console.error(`Drone operation did not finish during shutdown: ${error.message}`);
  }

  await new Promise((resolve) => wss.close(resolve));
  if (server.listening) {
    await new Promise((resolve) => server.close(resolve));
  }
}

process.once('SIGINT', () => { void shutdown('SIGINT'); });
process.once('SIGTERM', () => { void shutdown('SIGTERM'); });
