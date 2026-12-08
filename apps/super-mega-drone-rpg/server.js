import { createWebServer } from '../common/ssl.js';
import { readFileSync, readdirSync, existsSync, mkdirSync, writeFileSync, renameSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
import { startGazeboWorldContainer } from './gazebo.js';
import dgram from 'node:dgram';
import * as mavlink from './mavlink.js';

const here = path.dirname(fileURLToPath(import.meta.url));
const config = {
  port: Number(process.env.PORT || 8091),
  assetsDir: process.env.SIMULATOR_ASSETS_PATH || '/opt/simulator/assets',
  osrmUrl: process.env.OSRM_URL || 'https://routing.openstreetmap.de/routed-foot/route/v1/driving',
  sslKeyPath: process.env.SSL_KEY_PATH || '',
  sslCertPath: process.env.SSL_CERT_PATH || '',
  Image: process.env.DRONE_IMAGE || 'simulator-drone',
  gazeboContainerName: process.env.GAZEBO_CONTAINER_NAME || 'simulator-gazebo-1',
  gazeboRuntimeImage: process.env.GAZEBO_RUNTIME_IMAGE || 'simulator-gazebo:local',
  gazeboGui: String(process.env.GAZEBO_GUI || 'false').toLowerCase() === 'true',
  gzPartition: process.env.GZ_PARTITION || 'oulu-simulation',
  world: process.env.GZ_WORLD || 'Oulu_market_square',
  worldSdf: process.env.GZ_WORLD_SDF || '',
  simulatorAssetsHostPath: process.env.SIMULATOR_ASSETS_HOST_PATH || '',
  simulatorLogsHostPath: process.env.SIMULATOR_LOGS_HOST_PATH || '',
  simulatorSnapshotsHostPath: process.env.SIMULATOR_SNAPSHOTS_HOST_PATH || '',
  lastSimRunLogsHostDir: process.env.LAST_SIM_RUN_LOG_HOST_DIR || '/tmp/smdr-last-sim-run',
  qgcHost: process.env.QGC_HOST || '127.0.0.1',
  display: process.env.DISPLAY || '',
  revealedMapDir: process.env.REVEALED_MAP_DIR || '/opt/simulator/revealed_map',
};

function xmlValue(xml, tag) {
  const m = new RegExp(`<${tag}>([\\s\\S]*?)</${tag}>`, 'i').exec(xml || '');
  return m ? m[1].trim() : null;
}

function readJson(file) {
  return JSON.parse(readFileSync(file, 'utf8'));
}

function polygonFromFootprintFile(worldSdfPath) {
  const footprintPath = path.join(path.dirname(worldSdfPath), 'world_footprint.geojson');
  if (!existsSync(footprintPath)) return null;
  try {
    const data = readJson(footprintPath);
    const geometry = data.type === 'Feature' ? data.geometry : data;
    const ring = geometry?.type === 'Polygon' ? geometry.coordinates?.[0] : null;
    if (Array.isArray(ring) && ring.length >= 4 && ring.every((p) => Array.isArray(p) && p.length >= 2 && Number.isFinite(Number(p[0])) && Number.isFinite(Number(p[1])))) {
      return { type: 'Polygon', coordinates: [ring] };
    }
  } catch {}
  return null;
}

function polygonFromSdf(worldSdfPath, xml) {
  const spherical = /<spherical_coordinates>([\s\S]*?)<\/spherical_coordinates>/i.exec(xml)?.[1];
  const terrain = /<heightmap>([\s\S]*?)<\/heightmap>/i.exec(xml)?.[1];
  const lat = Number(xmlValue(spherical || '', 'latitude_deg'));
  const lon = Number(xmlValue(spherical || '', 'longitude_deg'));
  const elev = Number(xmlValue(spherical || '', 'elevation') || 0);
  const heading = Number(xmlValue(spherical || '', 'heading_deg') || 0);
  const size = (xmlValue(terrain || '', 'size') || '').split(/\s+/).map(Number);
  if (!spherical || !terrain || !Number.isFinite(lat) || !Number.isFinite(lon) || size.length < 2 || !size.slice(0,2).every((n) => Number.isFinite(n) && n > 0)) return null;
  const [width, height] = size;
  const latRad = lat * Math.PI / 180;
  // WGS84 approx (same as drone-master)
  const a = 6378137;
  const f = 1 / 298.257223563;
  const e2 = 2*f - f*f;
  const sinLat = Math.sin(latRad);
  const denom = Math.sqrt(1 - e2 * sinLat * sinLat);
  const primeVertical = a / denom;
  const meridional = a * (1 - e2) / (denom ** 3);
  const toGps = (x, y) => {
    const east = x * Math.cos(heading * Math.PI / 180) - y * Math.sin(heading * Math.PI / 180);
    const north = x * Math.sin(heading * Math.PI / 180) + y * Math.cos(heading * Math.PI / 180);
    return [
      lon + east / ((primeVertical + elev) * Math.cos(latRad)) * 180 / Math.PI,
      lat + north / (meridional + elev) * 180 / Math.PI,
    ];
  };
  const minX = -width / 2, maxX = width / 2, minY = -height / 2, maxY = height / 2;
  const ring = [toGps(minX, minY), toGps(maxX, minY), toGps(maxX, maxY), toGps(minX, maxY), toGps(minX, minY)];
  return { type: 'Polygon', coordinates: [ring] };
}

function parseWorldGeoref(xml) {
  const spherical = /<spherical_coordinates>([\s\S]*?)<\/spherical_coordinates>/i.exec(xml)?.[1];
  const terrain = /<heightmap>([\s\S]*?)<\/heightmap>/i.exec(xml)?.[1];
  const lat = Number(xmlValue(spherical || '', 'latitude_deg'));
  const lon = Number(xmlValue(spherical || '', 'longitude_deg'));
  const elevation = Number(xmlValue(spherical || '', 'elevation') || 0);
  const headingDeg = Number(xmlValue(spherical || '', 'heading_deg') || 0);
  const size = (xmlValue(terrain || '', 'size') || '').split(/\s+/).map(Number);
  if (!spherical || !terrain || !Number.isFinite(lat) || !Number.isFinite(lon) || size.length < 2 || !size.slice(0,2).every((n) => Number.isFinite(n) && n > 0)) return null;
  const [width, height] = size;
  const latRad = lat * Math.PI / 180;
  const a = 6378137;
  const f = 1 / 298.257223563;
  const e2 = 2*f - f*f;
  const sinLat = Math.sin(latRad);
  const denom = Math.sqrt(1 - e2 * sinLat * sinLat);
  const primeVertical = a / denom;
  const meridional = a * (1 - e2) / (denom ** 3);
  return { originLat: lat, originLon: lon, elevation, headingDeg, width, height, primeVertical, meridional, latRad };
}

function scanWorldFootprints() {
  const worlds = [];
  const walk = (dir) => {
    let entries;
    try { entries = readdirSync(dir, { withFileTypes: true }); } catch { return; }
    for (const entry of entries) {
      const full = path.join(dir, entry.name);
      if (entry.isDirectory()) walk(full);
      else if (entry.isFile() && /\.(sdf|world)$/i.test(entry.name)) {
        try {
          const xml = readFileSync(full, 'utf8');
          const worldName = /<world\b[^>]*\bname=["']([^"']+)["']/i.exec(xml)?.[1] || path.basename(full, path.extname(full));
          const georef = parseWorldGeoref(xml);
          const footprint = polygonFromFootprintFile(full) || polygonFromSdf(full, xml);
          if (!footprint) continue;
          const rel = path.relative(config.assetsDir, full).split(path.sep).join('/');
          worlds.push({
            name: worldName,
            path: rel,
            sdfPath: full,
            footprint,
            georef,
          });
        } catch {}
      }
    }
  };
  walk(config.assetsDir);
  return worlds;
}

function sendJson(res, status, payload) {
  res.writeHead(status, { 'content-type': 'application/json', 'cache-control': 'no-store', 'access-control-allow-origin': '*' });
  res.end(JSON.stringify(payload));
}

function contentType(filePath) {
  if (filePath.endsWith('.html')) return 'text/html; charset=utf-8';
  if (filePath.endsWith('.js')) return 'application/javascript; charset=utf-8';
  if (filePath.endsWith('.css')) return 'text/css; charset=utf-8';
  if (filePath.endsWith('.json')) return 'application/json; charset=utf-8';
  if (filePath.endsWith('.png')) return 'image/png';
  if (filePath.endsWith('.svg')) return 'image/svg+xml';
  return 'application/octet-stream';
}

async function serveStatic(req, res) {
  const url = new URL(req.url, `http://${req.headers.host || 'localhost'}`);
  let pathname = url.pathname === '/' ? '/index.html' : url.pathname;
  const filePath = path.normalize(path.join(here, 'public', pathname));
  const publicDir = path.normalize(path.join(here, 'public'));
  if (!filePath.startsWith(publicDir)) { res.writeHead(403); res.end('Forbidden'); return; }
  try {
    const data = readFileSync(filePath);
    res.writeHead(200, { 'content-type': contentType(filePath), 'cache-control': 'no-store' });
    res.end(data);
  } catch {
    res.writeHead(404); res.end('Not found');
  }
}

function runDocker(args, { timeoutMs = 30000 } = {}) {
  return new Promise((resolve, reject) => {
    const child = spawn('docker', args, { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    const timer = setTimeout(() => { try { child.kill('SIGKILL'); } catch {} reject(new Error(`docker ${args.join(' ')} timed out`)); }, timeoutMs);
    child.once('error', (error) => { clearTimeout(timer); reject(error); });
    child.once('close', (code) => {
      clearTimeout(timer);
      if (code === 0) resolve(stdout.trim());
      else reject(new Error(stderr.trim() || `docker ${args.join(' ')} exited with code ${code}`));
    });
  });
}

async function containerExists(name) {
  const out = await runDocker(['ps', '-a', '--filter', `name=^/${name}$`, '--format', '{{.Names}}']);
  return out.split(/\r?\n/).map(s => s.trim()).filter(Boolean).includes(name);
}

async function stopAndRemoveContainer(name) {
  if (!await containerExists(name)) return;
  await runDocker(['rm', '-f', name], { timeoutMs: 30000 }).catch(() => {});
}

let nextDroneInstance = 0;
const groundZCache = new Map();

function runPythonJson(scriptPath, args, timeoutMs = 120000) {
  return new Promise((resolve, reject) => {
    const child = spawn('python3', [scriptPath, ...args], { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    const timer = setTimeout(() => {
      try { child.kill('SIGKILL'); } catch {}
      reject(new Error(`Timed out running ${path.basename(scriptPath)}`));
    }, timeoutMs);
    child.once('error', (error) => { clearTimeout(timer); reject(error); });
    child.once('close', (code) => {
      clearTimeout(timer);
      const textOut = stdout.trim();
      try {
        resolve(JSON.parse(textOut));
      } catch {
        if (code === 0) reject(new Error(`Invalid JSON from ${path.basename(scriptPath)}: ${textOut.slice(0, 500)}`));
        else reject(new Error(stderr.trim() || textOut || `${path.basename(scriptPath)} exited with code ${code}`));
      }
    });
  });
}

async function getHighestWorldZ(worldSdf) {
  const cached = groundZCache.get(worldSdf);
  if (cached) return cached;
  const script = path.resolve(here, '../../tools/world_highest_z.py');
  const result = await runPythonJson(script, [worldSdf, '--json']);
  if (!result.ok) throw new Error(result.error || 'Could not determine highest world Z.');
  const value = { highestZ: Number(result.z), source: result.source, warnings: result.warnings || [], at: Date.now() };
  groundZCache.set(worldSdf, value);
  return value;
}

async function getGroundZAt(worldSdf, x, y) {
  const highest = await getHighestWorldZ(worldSdf);
  const script = path.resolve(here, '../../tools/world_raycast_down.py');
  const result = await runPythonJson(script, [worldSdf, '--x', String(x), '--y', String(y), '--z', String(highest.highestZ + 10), '--json']);
  const intersections = Array.isArray(result.intersections) ? result.intersections : [];
  return {
    ok: Boolean(result.ok),
    x, y,
    highestWorldZ: highest.highestZ,
    highestWorldZSource: highest.source,
    originZ: Number(result.originZ),
    groundZ: intersections.length ? Number(intersections[0].z) : null,
    source: intersections.length ? intersections[0].source : null,
    intersections,
    warnings: [...(highest.warnings || []), ...(result.warnings || [])],
    error: result.ok ? null : (result.error || 'No downward intersection found below origin.'),
  };
}

async function startPx4Container(instance, model, x, y, z, droneId, yawRad = 0, opts = {}) {
  const containerName = `simulator-drone-${instance}`;
  if (await containerExists(containerName)) {
    await stopAndRemoveContainer(containerName);
  }
  const pose = `${x},${y},${z},0,0,${yawRad}`;
  const mavSysId = instance + 1;
  const gazeboModelName = `${model}_${instance}`;
  const videoInputPort = 5600 + instance;
  const videoOutputPort = Number(opts.videoOutputPort) || (5600 + instance);
  const tcpCommandPort = 9999 + instance * 10;
  const mavlinkLocalPort = 18571 + instance * 10;

  const dockerArgs = [
    'run', '-d',
    '--entrypoint', '/opt/simulator/apps/drone/entrypoint.sh',
    '--name', containerName,
    '--network', 'host',
    '-v', `${config.lastSimRunLogsHostDir}:/var/log/last_sim_run_logs:rw`,
  ];
  const assetsHostPath = config.simulatorAssetsHostPath || config.assetsDir;
  if (assetsHostPath) dockerArgs.push('-v', `${assetsHostPath}:/opt/simulator/assets:ro`);
  const logsHostPath = config.simulatorLogsHostPath || '';
  if (logsHostPath) dockerArgs.push('-v', `${logsHostPath}/drone_state:/opt/simulator/drone_state:rw`);
  if (config.simulatorSnapshotsHostPath) dockerArgs.push('-v', `${config.simulatorSnapshotsHostPath}:/opt/simulator/snapshots:rw`);

  const envArgs = [
    '-e', `DESPAWN_ON_EXIT=true`,
    '-e', `CRASH_MONITOR_ENABLED=false`,
    '-e', `DRONE_NAME=${droneId}`,
    '-e', `DRONE_MODEL=${model}`,
    '-e', `DRONE_INSTANCE=${instance}`,
    '-e', `MAV_SYS_ID=${mavSysId}`,
    '-e', `PX4_GZ_MODEL_POSE=${pose}`,
    '-e', `PX4_GZ_MODEL=${model}`,
    '-e', `DRONE_GAZEBO_MODEL_NAME=${gazeboModelName}`,
    '-e', `GZ_PARTITION=${config.gzPartition}`,
    '-e', `GZ_WORLD=${config.world}`,
    '-e', `GZ_WORLD_SDF=${config.worldSdf || ''}`,
    '-e', `DRONE_ORIGIN_WORLD_ID=${config.world || ''}`,
    '-e', `DRONE_STATE_SNAPSHOT_PATH=/opt/simulator/drone_state/${droneId}/drone_state_snapshot.json`,
    '-e', `VIDEO_INPUT_PORT=${videoInputPort}`,
    '-e', `VIDEO_OUTPUT_PORT=${videoOutputPort}`,
    '-e', `TCP_COMMAND_PORT=${tcpCommandPort}`,
    '-e', `MAVLINK_LOCAL_PORT=${mavlinkLocalPort}`,
    '-e', `QGC_HOST=${config.qgcHost}`,
    '-e', `LAST_SIM_RUN_LOG_DIR=/var/log/last_sim_run_logs`,
    '-e', `DRONE_GAZEBO_SPAWN_MODE=container`,
    '-e', `CREATE_FROM_SNAPSHOT=false`,
    '-e', `SNAPSHOT_ID=`,
    '-e', `SIMULATOR_SNAPSHOTS_DIR=/opt/simulator/snapshots`,
  ];

  await runDocker([...dockerArgs, ...envArgs, config.Image], { timeoutMs: 60000 });
  return { containerName, droneId, instance, model, pose };
}

async function ensureGazeboWorld(world) {
  const containerName = config.gazeboContainerName;
  const result = await startGazeboWorldContainer({
    containerName,
    image: config.gazeboRuntimeImage,
    worldSdf: world.sdfPath,
    worldName: world.name,
    partition: config.gzPartition,
    hostAssetsPath: config.simulatorAssetsHostPath || config.assetsDir,
    hostLogsPath: config.simulatorLogsHostPath || path.resolve(process.cwd(), '../../logs'),
    hostLastSimRunLogsPath: config.lastSimRunLogsHostDir,
    gui: config.gazeboGui,
    display: config.display,
    labels: { 'com.simulator.managed-by': 'smdr', 'com.simulator.world': world.name },
  });
  config.world = world.name;
  config.worldSdf = world.sdfPath;
  return result;
}

async function waitForGazeboReady(worldName, timeoutMs = 120000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    try {
      const out = await runDocker(['exec', config.gazeboContainerName, 'bash', '-lc',
        `source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh >/dev/null 2>&1 || true; gz service -i -s /world/${worldName}/scene/info >/dev/null 2>&1 && echo ready || true`
      ], { timeoutMs: 10000 });
      if (out.includes('ready')) return true;
    } catch {}
    await new Promise(r => setTimeout(r, 1000));
  }
  throw new Error(`Gazebo world ${worldName} did not become ready in time`);
}

function gpsToLocal(georef, lat, lon) {
  const { originLat, originLon, elevation, headingDeg, primeVertical, meridional, latRad } = georef;
  const heading = headingDeg * Math.PI / 180;
  const north = (lat - originLat) * (meridional + elevation) * Math.PI / 180;
  const east = (lon - originLon) * ((primeVertical + elevation) * Math.cos(latRad)) * Math.PI / 180;
  return {
    x: east * Math.cos(heading) + north * Math.sin(heading),
    y: -east * Math.sin(heading) + north * Math.cos(heading),
  };
}

async function readJsonBody(req) {
  let body = '';
  for await (const chunk of req) body += chunk;
  return JSON.parse(body || '{}');
}

function revealedMapFile() {
  return path.join(config.revealedMapDir, 'revealed_map.json');
}

function loadRevealedMap() {
  try {
    const file = revealedMapFile();
    if (!existsSync(file)) return { points: [] };
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const points = Array.isArray(data.points) ? data.points
      .map((p) => ({ lat: Number(p.lat), lon: Number(p.lon) }))
      .filter((p) => Number.isFinite(p.lat) && Number.isFinite(p.lon) && Math.abs(p.lat) <= 90 && Math.abs(p.lon) <= 180)
      : [];
    return { points };
  } catch {
    return { points: [] };
  }
}

function saveRevealedMap(points) {
  mkdirSync(config.revealedMapDir, { recursive: true });
  const file = revealedMapFile();
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), points }, null, 2));
  renameSync(tmp, file);
}

function mergeRevealedPoints(existing, incoming, minMeters = 10) {
  const out = existing.slice();
  for (const p of incoming) {
    const lat = Number(p.lat); const lon = Number(p.lon);
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) continue;
    const last = out[out.length - 1];
    if (last) {
      const d = haversineMeters(last.lat, last.lon, lat, lon);
      if (d < minMeters) continue;
    }
    out.push({ lat, lon });
    if (out.length > 10000) out.shift();
  }
  return out;
}

function haversineMeters(lat1, lon1, lat2, lon2) {
  const R = 6371000;
  const toRad = (v) => v * Math.PI / 180;
  const dLat = toRad(lat2 - lat1);
  const dLon = toRad(lon2 - lon1);
  const a = Math.sin(dLat/2)**2 + Math.cos(toRad(lat1))*Math.cos(toRad(lat2))*Math.sin(dLon/2)**2;
  return 2 * R * Math.asin(Math.sqrt(a));
}

async function postJson(url, payload) {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'content-type': 'application/json' },
    body: JSON.stringify(payload),
  });
  const text = await res.text();
  let data;
  try { data = JSON.parse(text); } catch { data = { raw: text }; }
  if (!res.ok) {
    const err = new Error(data?.error || `HTTP ${res.status}`);
    err.status = res.status;
    err.data = data;
    throw err;
  }
  return data;
}

let activeDrone = null; // { droneId, instance, model, x,y,z, videoOutputPort, mavlinkCommandPort, mavlinkReceivePort }
let controlSocket = null;
let controlSeq = 0;
let controlHeartbeatTimer = null;
let videoBridgeProcess = null;
const controlClients = new Set();

function buildManualControl(x, y, z, r, buttons = 0, target = 1) {
  // MANUAL_CONTROL (69): x,y,z,r int16, buttons uint16, target uint8
  const buf = Buffer.alloc(11);
  buf.writeInt16LE(x, 0);
  buf.writeInt16LE(y, 2);
  buf.writeInt16LE(z, 4);
  buf.writeInt16LE(r, 6);
  buf.writeUInt16LE(buttons, 8);
  buf.writeUInt8(target, 10);
  return buf;
}

function buildCommandLong(targetSystem, targetComponent, command, confirmation, params) {
  // COMMAND_LONG (76)
  const buf = Buffer.alloc(33);
  buf.writeFloatLE(params[0] ?? 0, 0);
  buf.writeFloatLE(params[1] ?? 0, 4);
  buf.writeFloatLE(params[2] ?? 0, 8);
  buf.writeFloatLE(params[3] ?? 0, 12);
  buf.writeFloatLE(params[4] ?? 0, 16);
  buf.writeFloatLE(params[5] ?? 0, 20);
  buf.writeFloatLE(params[6] ?? 0, 24);
  buf.writeUInt16LE(command, 28);
  buf.writeUInt8(targetSystem, 30);
  buf.writeUInt8(targetComponent, 31);
  buf.writeUInt8(confirmation, 32);
  return buf;
}

function sendManualControl({ x = 0, y = 0, z = 500, r = 0, buttons = 0 }) {
  if (!activeDrone) return;
  // x=pitch forward(-1000..1000), y=roll right, z=throttle 0..1000, r=yaw -1000..1000
  const payload = buildManualControl(
    Math.max(-1000, Math.min(1000, Math.round(x))),
    Math.max(-1000, Math.min(1000, Math.round(y))),
    Math.max(0, Math.min(1000, Math.round(z))),
    Math.max(-1000, Math.min(1000, Math.round(r))),
    buttons,
    activeDrone.instance + 1
  );
  // MANUAL_CONTROL message id 69
  sendControlMavlink(69, payload);
}

function sendArmDisarm(arm) {
  if (!activeDrone) return;
  // MAV_CMD_COMPONENT_ARM_DISARM = 400
  const payload = buildCommandLong(activeDrone.instance + 1, 1, 400, 0, [arm ? 1 : 0, 0,0,0,0,0,0]);
  // COMMAND_LONG = 76
  sendControlMavlink(76, payload);
}

function sendControlMavlink(msgId, payload) {
  if (!activeDrone) return;
  const frame = mavlink.encodeFrame(msgId, payload, 255, 0, controlSeq & 0xff);
  controlSeq = (controlSeq + 1) & 0xff;
  if (!controlSocket) {
    controlSocket = dgram.createSocket('udp4');
    try { controlSocket.bind(activeDrone.mavlinkReceivePort); } catch {}
  }
  controlSocket.send(frame, 0, frame.length, activeDrone.mavlinkCommandPort, '127.0.0.1');
}

function startControlHeartbeat() {
  stopControlHeartbeat();
  controlHeartbeatTimer = setInterval(() => {
    try {
      sendControlMavlink(mavlink.MAV_MSG_ID.HEARTBEAT, mavlink.buildHeartbeat(255, 0));
    } catch {}
  }, 1000);
}

function stopControlHeartbeat() {
  if (controlHeartbeatTimer) { clearInterval(controlHeartbeatTimer); controlHeartbeatTimer = null; }
}

function startVideoBridge(instance) {
  if (videoBridgeProcess) { try { videoBridgeProcess.kill('SIGKILL'); } catch {} videoBridgeProcess = null; }
  const udpPort = 15600 + instance; // where drone video_text_overlay forwards
  const httpPort = 18080 + instance;
  const py = path.join(here, 'video_bridge.py');
  const child = spawn('python3', [py, '--port', String(udpPort), '--http-port', String(httpPort), '--host', '127.0.0.1'], {
    stdio: ['ignore', 'pipe', 'pipe']
  });
  child.stdout.on('data', d => console.log('[video_bridge]', d.toString().trim()));
  child.stderr.on('data', d => console.log('[video_bridge:err]', d.toString().trim()));
  child.on('exit', (code) => console.log('[video_bridge] exited', code));
  videoBridgeProcess = child;
  return { udpPort, httpPort };
}

function getControlStatus() {
  if (!activeDrone) return { active: false };
  return {
    active: true,
    droneId: activeDrone.droneId,
    instance: activeDrone.instance,
    model: activeDrone.model,
    videoHttpPort: 18080 + activeDrone.instance,
    videoPath: `/api/video-stream?instance=${activeDrone.instance}`,
  };
}

const { server, protocol } = await createWebServer({
  keyPath: config.sslKeyPath,
  certPath: config.sslCertPath,
  name: 'super-mega-drone-rpg',
  handler: async (req, res) => {
    const url = new URL(req.url, `http://${req.headers.host || 'localhost'}`);
    if (req.method === 'GET' && url.pathname === '/api/config') {
      return sendJson(res, 200, { osrmUrl: config.osrmUrl });
    }
    if (req.method === 'GET' && url.pathname === '/api/world-footprints') {
      try {
        const worlds = scanWorldFootprints();
        return sendJson(res, 200, { worlds });
      } catch (error) {
        return sendJson(res, 500, { error: error.message, worlds: [] });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/revealed-map') {
      const data = loadRevealedMap();
      return sendJson(res, 200, data);
    }
    if (req.method === 'POST' && url.pathname === '/api/revealed-map') {
      try {
        const payload = await readJsonBody(req);
        const incoming = Array.isArray(payload.points) ? payload.points : [];
        const current = loadRevealedMap().points;
        const merged = mergeRevealedPoints(current, incoming, 10);
        saveRevealedMap(merged);
        return sendJson(res, 200, { ok: true, count: merged.length });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/control/status') {
      return sendJson(res, 200, getControlStatus());
    }
    if (req.method === 'POST' && url.pathname === '/api/control/start') {
      try {
        if (!activeDrone) return sendJson(res, 400, { error: 'No active drone. Use Fly drone first.' });
        startControlHeartbeat();
        const video = startVideoBridge(activeDrone.instance);
        return sendJson(res, 200, { ok: true, ...getControlStatus(), video });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/control/manual') {
      try {
        if (!activeDrone) return sendJson(res, 400, { error: 'No active drone' });
        const payload = await readJsonBody(req);
        sendManualControl(payload || {});
        return sendJson(res, 200, { ok: true });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/control/arm') {
      try {
        if (!activeDrone) return sendJson(res, 400, { error: 'No active drone' });
        const payload = await readJsonBody(req);
        sendArmDisarm(!!payload.arm);
        return sendJson(res, 200, { ok: true });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/video-stream') {
      if (!activeDrone) { res.writeHead(404); res.end('No active drone'); return; }
      const port = 18080 + activeDrone.instance;
      const proxyReq = (await import('node:http')).default.request({ hostname: '127.0.0.1', port, path: '/stream', method: 'GET' }, (proxyRes) => {
        res.writeHead(proxyRes.statusCode || 200, proxyRes.headers);
        proxyRes.pipe(res);
      });
      proxyReq.on('error', (e) => { if (!res.headersSent) { res.writeHead(502); res.end(String(e.message)); } });
      req.on('close', () => { try { proxyReq.destroy(); } catch {} });
      proxyReq.end();
      return;
    }
    if (req.method === 'POST' && url.pathname === '/api/fly-drone') {
      try {
        const payload = await readJsonBody(req);
        const lat = Number(payload.lat);
        const lon = Number(payload.lon);
        const worldPath = String(payload.worldPath || '');
        const model = String(payload.model || 'x500_mono_cam');
        if (!Number.isFinite(lat) || !Number.isFinite(lon)) return sendJson(res, 400, { error: 'lat/lon required' });
        if (!worldPath) return sendJson(res, 400, { error: 'worldPath required' });

        const worlds = scanWorldFootprints();
        const world = worlds.find((w) => w.path === worldPath);
        if (!world) return sendJson(res, 404, { error: `World not found: ${worldPath}` });
        if (!world.georef) return sendJson(res, 400, { error: 'World has no georef data for coordinate conversion' });

        const local = gpsToLocal(world.georef, lat, lon);
        const halfW = world.georef.width / 2;
        const halfH = world.georef.height / 2;
        const margin = 5;
        const x = Math.max(-halfW + margin, Math.min(halfW - margin, local.x));
        const y = Math.max(-halfH + margin, Math.min(halfH - margin, local.y));

        // Probe ground Z using the same raycast helper as Drone Master.
        let groundZ = null;
        try {
          const ground = await getGroundZAt(world.sdfPath, x, y);
          if (ground && Number.isFinite(Number(ground.groundZ))) {
            groundZ = Number(ground.groundZ);
          } else {
            console.warn('[smdr] Ground raycast returned no intersection, using fallback z.', ground?.error || ground);
          }
        } catch (err) {
          console.warn('[smdr] Ground raycast failed, using fallback z:', err.message);
        }
        const spawnHeightAboveGround = 2;
        const z = groundZ !== null ? groundZ + spawnHeightAboveGround : (Number.isFinite(Number(payload.z)) ? Number(payload.z) : 2);

        console.log(`[smdr] Fly drone requested: world=${world.path} gps=(${lat},${lon}) local=(${x.toFixed(2)},${y.toFixed(2)},${z.toFixed(2)}) groundZ=${groundZ}`);

        // 1) Start/select gazebo world container for this world
        const gazeboResult = await ensureGazeboWorld(world);
        console.log(`[smdr] Gazebo world start: ${JSON.stringify(gazeboResult)}`);

        // 2) Wait for Gazebo world to be ready
        await waitForGazeboReady(world.name, 120000);

        // 3) Spawn drone container at mapped position
        const instance = nextDroneInstance++;
        const droneId = `${model}_${instance}`;
        const videoOutputPort = 15600 + instance; // SMDR video bridge listens here
        const spawnResult = await startPx4Container(instance, model, x, y, z, droneId, 0, { videoOutputPort });

        activeDrone = {
          droneId, instance, model, x, y, z,
          videoOutputPort,
          mavlinkCommandPort: 18600 + instance * 10,
          mavlinkReceivePort: 14600 + instance * 10,
        };

        return sendJson(res, 200, { ok: true, world: { name: world.name, path: world.path }, local: { x, y, z }, groundZ, gazeboResult, spawnResult, control: getControlStatus() });
      } catch (error) {
        console.error('[smdr] fly-drone failed:', error.message);
        return sendJson(res, 500, { error: error.message });
      }
    }
    return serveStatic(req, res);
  },
});


server.listen(config.port, () => {
  console.log(`[smdr] Super Mega Drone RPG listening on ${protocol} port ${config.port}`);
  console.log(`[smdr] Assets dir: ${config.assetsDir}`);
});
