import { createWebServer } from '../common/ssl.js';
import { readFileSync, readdirSync, existsSync, mkdirSync, writeFileSync, renameSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { spawn } from 'node:child_process';
import net from 'node:net';
import crypto from 'node:crypto';
import { startGazeboWorldContainer } from './gazebo.js';
import dgram from 'node:dgram';
import * as mavlink from './mavlink.js';
import { Px4Telemetry } from './px4-telemetry.js';
import { clearPlayerTracks } from './clear-player-tracks.mjs';

const here = path.dirname(fileURLToPath(import.meta.url));
const makerPublicDir = path.resolve(here, '../super-mega-drone-rpg-maker/public');
const config = {
  port: Number(process.env.PORT || 8091),
  assetsDir: process.env.SIMULATOR_ASSETS_PATH || '/opt/simulator/assets',
  osrmUpstream: (process.env.OSRM_UPSTREAM || 'https://routing.openstreetmap.de').replace(/\/$/, ''),
  osrmUrl: '/api/osrm/routed-foot/route/v1/driving',
  osrmLocalUrl: (process.env.OSRM_LOCAL_URL || 'http://127.0.0.1:5000').replace(/\/$/, ''),
  osrmLocalProxyBase: '/api/osrm-local',
  osrmMapsDir: process.env.OSRM_MAPS_DIR || '/opt/simulator/geofabrik_maps',
  overpassUpstream: (process.env.OVERPASS_UPSTREAM || 'https://overpass-api.de').replace(/\/$/, ''),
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
  mapObjectsDir: process.env.MAP_OBJECTS_DIR || '/opt/simulator/map_objects',
  cameraMavlinkHost: process.env.SMDR_CAMERA_MAVLINK_HOST || '127.0.0.1',
  cameraMavlinkPort: Number(process.env.SMDR_CAMERA_MAVLINK_PORT || 14690),
  cameraStaleMs: Number(process.env.SMDR_CAMERA_STALE_MS || 15000),
  escortMode: process.env.ESCORT_MODE || '', // '', 'escorter', 'attacker'
  escortSessionFile: process.env.ESCORT_SESSION_FILE || '',
  escortEscorterPort: Number(process.env.ESCORT_ESCORTER_PORT || 8095),
  escortAttackerPort: Number(process.env.ESCORT_ATTACKER_PORT || 8096),
  escortEscorterUrl: process.env.ESCORT_ESCORTER_URL || '',
  escortAttackerUrl: process.env.ESCORT_ATTACKER_URL || '',
};

clearPlayerTracks(config.mapObjectsDir);

const ESCORT_START = { lat: 60.17069, lon: 24.93922 };
const ESCORT_GOAL = { lat: 60.17974, lon: 25.03398 };
const ESCORT_LOS_M = 120;
const ESCORT_DRONE_HIT_M = 15;
const ESCORT_GOAL_M = 20;

function offsetLatLonMeters(lat, lon, northM, eastM) {
  const dLat = northM / 111320;
  const dLon = eastM / (111320 * Math.cos(lat * Math.PI / 180) || 1);
  return { lat: lat + dLat, lon: lon + dLon };
}

function escortDefaultState() {
  const attackerStart = offsetLatLonMeters(ESCORT_START.lat, ESCORT_START.lon, 0, 200);
  return {
    version: 1,
    status: 'active', // active | escorter_won | attacker_won
    winner: null,
    escortStart: { ...ESCORT_START },
    goal: { ...ESCORT_GOAL },
    escorter: { lat: ESCORT_START.lat, lon: ESCORT_START.lon, updatedAt: null },
    attacker: { lat: attackerStart.lat, lon: attackerStart.lon, updatedAt: null },
    attackerDrones: [], // {id,lat,lon,heading,updatedAt}
    updatedAt: new Date().toISOString(),
  };
}

function loadEscortSession() {
  if (!config.escortSessionFile) return escortDefaultState();
  try {
    if (!existsSync(config.escortSessionFile)) {
      const s = escortDefaultState();
      saveEscortSession(s);
      return s;
    }
    return JSON.parse(readFileSync(config.escortSessionFile, 'utf8'));
  } catch {
    return escortDefaultState();
  }
}

function saveEscortSession(state) {
  if (!config.escortSessionFile) return;
  mkdirSync(path.dirname(config.escortSessionFile), { recursive: true });
  const tmp = config.escortSessionFile + '.tmp';
  state.updatedAt = new Date().toISOString();
  writeFileSync(tmp, JSON.stringify(state, null, 2));
  renameSync(tmp, config.escortSessionFile);
}

function escortRoleView(state, role) {
  const self = role === 'attacker' ? state.attacker : state.escorter;
  const other = role === 'attacker' ? state.escorter : state.attacker;
  const drones = Array.isArray(state.attackerDrones) ? state.attackerDrones : [];
  let otherVisible = false;
  if (other && Number.isFinite(other.lat) && Number.isFinite(other.lon) && self && Number.isFinite(self.lat) && Number.isFinite(self.lon)) {
    const d = haversineMeters(self.lat, self.lon, other.lat, other.lon);
    if (d <= ESCORT_LOS_M) otherVisible = true;
    // attacker drones give attacker LOS to escorter
    if (role === 'attacker' && !otherVisible) {
      for (const dr of drones) {
        if (Number.isFinite(dr.lat) && Number.isFinite(dr.lon) && haversineMeters(dr.lat, dr.lon, other.lat, other.lon) <= ESCORT_LOS_M) { otherVisible = true; break; }
      }
    }
    // escorter sees attacker drones if in escorter's LOS? useful; prompt only specifies player icons but this is reasonable
  }
  const visibleDrones = drones.filter((dr) => {
    if (!Number.isFinite(dr.lat) || !Number.isFinite(dr.lon) || !self) return false;
    // attacker sees own drones always; escorter sees drones in LOS
    if (role === 'attacker') return true;
    return haversineMeters(self.lat, self.lon, dr.lat, dr.lon) <= ESCORT_LOS_M;
  });
  return {
    mode: config.escortMode,
    status: state.status,
    winner: state.winner,
    goal: state.goal,
    escortStart: state.escortStart,
    self: self || null,
    other: otherVisible ? other : null,
    otherVisible,
    attackerDrones: visibleDrones,
    attackerDroneCount: drones.length,
    escorterUrl: config.escortEscorterUrl,
    attackerUrl: config.escortAttackerUrl,
    losM: ESCORT_LOS_M,
  };
}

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

async function serveStatic(req, res, publicDirOverride = null) {
  const url = new URL(req.url, `http://${req.headers.host || 'localhost'}`);
  let pathname = url.pathname === '/' ? '/index.html' : url.pathname;
  const publicDir = path.normalize(publicDirOverride || path.join(here, 'public'));
  const filePath = path.normalize(path.join(publicDir, pathname));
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
  // Always attempt removal so stale/conflicting containers don't block spawn (same idea as drone-master).
  try {
    await runDocker(['stop', '-t', '5', name], { timeoutMs: 15000 });
  } catch (error) {
    if (!/No such container|is not running/i.test(error.message || '')) {
      console.warn(`[smdr] stop ${name}: ${error.message}`);
    }
  }
  for (let attempt = 1; attempt <= 2; attempt++) {
    try {
      await runDocker(['rm', '-f', name], { timeoutMs: 30000 });
      return;
    } catch (error) {
      if (/No such container|already in progress|removal of container/i.test(error.message || '')) return;
      console.warn(`[smdr] rm ${name} attempt ${attempt} failed: ${error.message}`);
      if (attempt === 2) throw new Error(`Failed to remove existing container ${name}: ${error.message}`);
      try { await runDocker(['kill', name], { timeoutMs: 10000 }); } catch {}
    }
  }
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
  // For spawn ground we prefer the lowest intersection (actual terrain/ground), not first hit (which may be a roof/canopy).
  let groundHit = null;
  if (intersections.length) {
    groundHit = intersections.reduce((best, hit) => {
      const z = Number(hit?.z);
      if (!Number.isFinite(z)) return best;
      if (!best || z < Number(best.z)) return hit;
      return best;
    }, null);
  }
  return {
    ok: Boolean(result.ok),
    x, y,
    highestWorldZ: highest.highestZ,
    highestWorldZSource: highest.source,
    originZ: Number(result.originZ),
    groundZ: groundHit ? Number(groundHit.z) : null,
    source: groundHit ? groundHit.source : null,
    intersections,
    warnings: [...(highest.warnings || []), ...(result.warnings || [])],
    error: result.ok ? null : (result.error || 'No downward intersection found below origin.'),
  };
}

async function startPx4Container(instance, model, x, y, z, droneId, yawRad = 0, opts = {}) {
  const containerName = `simulator-drone-${instance}`;
  // Remove any stale container with the same name before spawning (matches drone-master behavior).
  await stopAndRemoveContainer(containerName);
  const pose = `${x},${y},${z},0,0,${yawRad}`;
  const mavSysId = instance + 1;
  const gazeboModelName = `${model}_${instance}`;
  const videoInputPort = 5600 + instance; // GstCameraSystem UDP out for this instance
  const videoOutputPort = Number(opts.videoOutputPort) || (5600 + instance); // where video_text_overlay forwards (SMDR bridge listens here)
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
    '-e', `PX4_GZ_MODEL_NAME=${gazeboModelName}`,
    '-e', `DRONE_GAZEBO_MODEL_NAME=${gazeboModelName}`,
    '-e', `PX4_GZ_WORLD=${config.world}`,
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
    '-e', `VIDEO_CONTROLS_EXTRA_HOST=${config.cameraMavlinkHost}`,
    '-e', `VIDEO_CONTROLS_EXTRA_PORT=${config.cameraMavlinkPort}`,
    '-e', `VIDEO_EXTRA_OUTPUT_HOST=127.0.0.1`,
    '-e', `VIDEO_EXTRA_OUTPUT_PORT=${videoOutputPort}`,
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
        `export GZ_PARTITION=${shellQuote(config.gzPartition)}; source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh >/dev/null 2>&1 || true; gz service -i -s /world/${worldName}/scene/info >/dev/null 2>&1 && echo ready || true`
      ], { timeoutMs: 10000 });
      if (out.includes('ready')) return true;
    } catch {}
    await new Promise(r => setTimeout(r, 1000));
  }
  throw new Error(`Gazebo world ${worldName} did not become ready in time`);
}

function shellQuote(value) {
  return `'${String(value).replace(/'/g, `'\''`)}'`;
}

async function removeGazeboModel(worldName, modelName) {
  const cmd = [
    `export GZ_PARTITION=${shellQuote(config.gzPartition)}`,
    'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true',
    'source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh >/dev/null 2>&1 || true',
    `gz service -s /world/${worldName}/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 --req ${JSON.stringify(`type: 2, name: \"${modelName}\"`)}`
  ].join('; ');
  try { await runDocker(['exec', config.gazeboContainerName, 'bash', '-lc', cmd], { timeoutMs: 15000 }); } catch {}
}

async function runGazeboSpawn(worldName, modelName, model, x, y, z, yawRad = 0) {
  const modelPath = `/opt/PX4-Autopilot/Tools/simulation/gz/models/${model}/model.sdf`;
  const halfYaw = yawRad / 2;
  const qz = Math.sin(halfYaw);
  const qw = Math.cos(halfYaw);
  const request = `sdf_filename: \"${modelPath}\", name: \"${modelName}\", pose: { position: { x: ${x} y: ${y} z: ${z} } orientation: { z: ${qz} w: ${qw} } }`;
  const cmd = [
    `export GZ_PARTITION=${shellQuote(config.gzPartition)}`,
    'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true',
    'source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh >/dev/null 2>&1 || true',
    `gz service -s /world/${worldName}/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 --req ${JSON.stringify(request)}`
  ].join('; ');
  let lastOut = '';
  for (let attempt = 1; attempt <= 5; attempt++) {
    try {
      const out = await runDocker(['exec', config.gazeboContainerName, 'bash', '-lc', cmd], { timeoutMs: 30000 });
      lastOut = (out || '').trim();
      if (/data:\s*true/i.test(out)) {
        console.log(`[smdr] Gazebo model spawned: ${modelName} (${model}) at (${x},${y},${z}) (attempt ${attempt})`);
        return;
      }
      console.warn(`[smdr] Spawn attempt ${attempt} not confirmed for ${modelName}: ${lastOut || 'empty response'}`);
    } catch (err) {
      lastOut = err.message;
      console.warn(`[smdr] Spawn attempt ${attempt} failed for ${modelName}: ${err.message}`);
    }
    await new Promise(r => setTimeout(r, 2000));
  }
  throw new Error(`Gazebo did not confirm model creation for ${modelName}: ${lastOut || 'empty response'}`);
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

function safeEntityId(raw) {
  const id = String(raw || 'player').replace(/[^A-Za-z0-9._-]+/g, '_').slice(0, 120) || 'player';
  return id;
}
function revealedMapFile(entityId = 'player') {
  return path.join(config.revealedMapDir, `revealed_map_${safeEntityId(entityId)}.json`);
}

function isObjectMode(mode) {
  return mode === 'jammer' || mode === 'snatcher' || mode === 'radar' || mode === 'charging_station' || mode === 'drainer';
}

function normalizeNpc(input) {
  if (!input || typeof input !== 'object') return null;
  const lat = Number(input.lat);
  const lon = Number(input.lon);
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || Math.abs(lat) > 90 || Math.abs(lon) > 180) return null;
  const rawMode = String(input.mode || '').trim();
  if (isObjectMode(rawMode)) return null; // objects are stored separately
  const mode = (rawMode === 'wander' || rawMode === 'grunt' || rawMode === 'follower' || rawMode === 'stand') ? rawMode : 'stand';
  const wanderRadiusM = Math.max(5, Math.min(500, Number(input.wanderRadiusM) || 30));
  const nameDefault = mode === 'grunt' ? 'Grunt' : (mode === 'follower' ? 'Follower' : 'NPC');
  const ownerPlayerId = typeof input.ownerPlayerId === 'string' ? input.ownerPlayerId.slice(0, 80) : (input.ownerPlayerId == null ? null : String(input.ownerPlayerId).slice(0, 80));
  const ownerName = typeof input.ownerName === 'string' ? input.ownerName.slice(0, 60) : (input.ownerName == null ? null : String(input.ownerName).slice(0, 60));
  return {
    id: typeof input.id === 'string' && input.id ? input.id : `npc_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 8)}`,
    name: String(input.name || nameDefault).slice(0, 60),
    lat, lon,
    mode,
    wanderRadiusM,
    ownerPlayerId: ownerPlayerId || null,
    ownerName: ownerName || null,
  };
}

function normalizeObject(input) {
  if (!input || typeof input !== 'object') return null;
  const lat = Number(input.lat);
  const lon = Number(input.lon);
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || Math.abs(lat) > 90 || Math.abs(lon) > 180) return null;
  const mode = isObjectMode(String(input.mode || '').trim()) ? String(input.mode).trim() : null;
  if (!mode) return null;
  const nameDefault = mode === 'jammer' ? 'Jammer' : (mode === 'snatcher' ? 'Snatcher' : (mode === 'radar' ? 'Radar' : (mode === 'charging_station' ? 'Charging station' : 'Drainer')));
  const ownerPlayerId = typeof input.ownerPlayerId === 'string' ? input.ownerPlayerId.slice(0, 80) : (input.ownerPlayerId == null ? null : String(input.ownerPlayerId).slice(0, 80));
  const ownerName = typeof input.ownerName === 'string' ? input.ownerName.slice(0, 60) : (input.ownerName == null ? null : String(input.ownerName).slice(0, 60));
  return {
    id: typeof input.id === 'string' && input.id ? input.id : `obj_${Date.now().toString(36)}_${Math.random().toString(36).slice(2, 8)}`,
    name: String(input.name || nameDefault).slice(0, 60),
    lat, lon,
    mode,
    ownerPlayerId: ownerPlayerId || null,
    ownerName: ownerName || null,
  };
}

function loadNpcs() {
  try {
    const file = path.join(config.mapObjectsDir, 'npcs.json');
    if (!existsSync(file)) return { version: 1, npcs: [] };
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const raw = Array.isArray(data.npcs) ? data.npcs : [];
    // Migration safety: ignore object entries if they still exist in old npcs.json
    const npcs = raw.filter((n) => !isObjectMode(String(n?.mode || '').trim())).map(normalizeNpc).filter(Boolean);
    return { version: 1, npcs };
  } catch {
    return { version: 1, npcs: [] };
  }
}

function saveNpcs(data) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = path.join(config.mapObjectsDir, 'npcs.json');
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), npcs: data.npcs }, null, 2));
  renameSync(tmp, file);
}

function loadObjects() {
  try {
    const objectsFile = path.join(config.mapObjectsDir, 'objects.json');
    let objects = [];
    if (existsSync(objectsFile)) {
      const data = JSON.parse(readFileSync(objectsFile, 'utf8'));
      objects = Array.isArray(data.objects) ? data.objects.map(normalizeObject).filter(Boolean) : [];
    }

    // Migration: move object-mode entries from old npcs.json into objects store (in memory).
    const npcsFile = path.join(config.mapObjectsDir, 'npcs.json');
    if (existsSync(npcsFile)) {
      const legacy = JSON.parse(readFileSync(npcsFile, 'utf8'));
      const legacyObjects = Array.isArray(legacy.npcs) ? legacy.npcs.filter((n) => isObjectMode(String(n?.mode || '').trim())).map(normalizeObject).filter(Boolean) : [];
      if (legacyObjects.length) {
        const seen = new Set(objects.map(o => o.id));
        for (const o of legacyObjects) { if (!seen.has(o.id)) { objects.push(o); seen.add(o.id); } }
      }
    }
    return { version: 1, objects };
  } catch {
    return { version: 1, objects: [] };
  }
}

function saveObjects(data) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = path.join(config.mapObjectsDir, 'objects.json');
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), objects: data.objects }, null, 2));
  renameSync(tmp, file);
}

function playersStateFile() {
  return path.join(config.mapObjectsDir, 'players_state.json');
}

function loadPlayersState() {
  try {
    const file = playersStateFile();
    if (!existsSync(file)) return { nextPlayerNum: 1, players: [] };
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const players = Array.isArray(data.players) ? data.players : [];
    const nextPlayerNum = Number.isFinite(Number(data.nextPlayerNum)) ? Math.max(1, Number(data.nextPlayerNum)) : 1;
    return { nextPlayerNum, players };
  } catch {
    return { nextPlayerNum: 1, players: [] };
  }
}

function savePlayersState() {
  try {
    mkdirSync(config.mapObjectsDir, { recursive: true });
    const players = Array.from(serverGameState.players.values()).map((p) => {
      const hasPos = hasValidGeoPosition(p.lat, p.lon);
      return {
        id: p.id,
        playerNum: p.playerNum,
        name: p.name,
        lat: hasPos ? Number(p.lat) : null,
        lon: hasPos ? Number(p.lon) : null,
        heading: Number.isFinite(Number(p.heading)) ? Number(p.heading) : null,
        updatedAt: p.updatedAt || Date.now(),
      };
    });
    const file = playersStateFile();
    const tmp = file + '.tmp';
    writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), nextPlayerNum, players }, null, 2));
    renameSync(tmp, file);
  } catch (e) {
    console.warn('[smdr] failed to save players state:', e?.message || e);
  }
}

const _loadedPlayersState = loadPlayersState();
let nextPlayerNum = Math.max(1, Number(_loadedPlayersState.nextPlayerNum) || 1);

// In-memory game state (NPCs/objects persisted to disk; players persisted to disk; drones runtime-only)
const serverGameState = {
  npcs: loadNpcs().npcs || [],
  objects: loadObjects().objects || [],
  drones: new Map(),  // id -> {id, kind, lat, lon, heading, ownerPlayerId, name, updatedAt}
  players: new Map(), // id -> {id, name, lat, lon, heading, updatedAt}
  noFlyZones: loadNoFlyZones(),
  mineZones: loadMineZones(),
  objectiveZones: loadObjectiveZones(),
};

// Restore persisted players (offline until they reconnect)
for (const p of (_loadedPlayersState.players || [])) {
  if (!p || !p.id) continue;
  const id = String(p.id).slice(0, 80);
  const playerNum = Number.isFinite(Number(p.playerNum)) ? Number(p.playerNum) : null;
  if (playerNum != null) nextPlayerNum = Math.max(nextPlayerNum, playerNum + 1);
  const lat = hasValidGeoPosition(p.lat, p.lon) ? Number(p.lat) : null;
  const lon = hasValidGeoPosition(p.lat, p.lon) ? Number(p.lon) : null;
  serverGameState.players.set(id, {
    id,
    playerNum: playerNum ?? nextPlayerNum++,
    name: String(p.name || (playerNum ? `Player ${playerNum}` : 'Player')).slice(0, 40),
    lat,
    lon,
    heading: Number.isFinite(Number(p.heading)) ? Number(p.heading) : null,
    routeCoords: [],
    target: null,
    speedMps: 20,
    updatedAt: Number(p.updatedAt) || Date.now(),
  });
}

function persistNpcs() {
  saveNpcs({ npcs: serverGameState.npcs });
}

function persistObjects() {
  saveObjects({ objects: serverGameState.objects || [] });
}

// One-time migration: if old npcs.json contained mixed objects, persist separated files.
try {
  const npcsFilePath = path.join(config.mapObjectsDir, 'npcs.json');
  const objectsFilePath = path.join(config.mapObjectsDir, 'objects.json');
  if (existsSync(npcsFilePath)) {
    const legacy = JSON.parse(readFileSync(npcsFilePath, 'utf8'));
    const legacyHadObjects = Array.isArray(legacy?.npcs) && legacy.npcs.some((n) => isObjectMode(String(n?.mode || '').trim()));
    if (legacyHadObjects || !existsSync(objectsFilePath)) {
      persistNpcs();
      persistObjects();
    }
  } else {
    persistNpcs();
    persistObjects();
  }
} catch (e) {
  console.warn('[smdr] npc/object migration persist failed:', e?.message || e);
}

function normalizeNoFlyZone(input) {
  if (!input || typeof input !== 'object') return null;
  const west = Number(input.west);
  const south = Number(input.south);
  const east = Number(input.east);
  const north = Number(input.north);
  if (![west,south,east,north].every(Number.isFinite)) return null;
  if (east <= west || north <= south) return null;
  if (Math.abs(west) > 180 || Math.abs(east) > 180 || Math.abs(south) > 90 || Math.abs(north) > 90) return null;
  return {
    id: typeof input.id === 'string' && input.id ? input.id.slice(0, 80) : `nfz_${Date.now().toString(36)}_${Math.random().toString(36).slice(2,8)}`,
    name: String(input.name || 'No Fly Zone').slice(0, 60),
    west, south, east, north,
    ownerPlayerId: typeof input.ownerPlayerId === 'string' ? input.ownerPlayerId.slice(0,80) : null,
    ownerName: typeof input.ownerName === 'string' ? input.ownerName.slice(0,60) : null,
    createdAt: input.createdAt || new Date().toISOString(),
  };
}

function noFlyZonesFile() {
  return path.join(config.mapObjectsDir, 'no_fly_zones.json');
}

function loadNoFlyZones() {
  try {
    const file = noFlyZonesFile();
    if (!existsSync(file)) return [];
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const zones = Array.isArray(data.zones) ? data.zones.map(normalizeNoFlyZone).filter(Boolean) : [];
    return zones;
  } catch {
    return [];
  }
}

function saveNoFlyZones(zones) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = noFlyZonesFile();
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), zones }, null, 2));
  renameSync(tmp, file);
}

function persistNoFlyZones() {
  saveNoFlyZones(serverGameState.noFlyZones || []);
}

function pointInNoFlyZone(lat, lon) {
  const zones = Array.isArray(serverGameState.noFlyZones) ? serverGameState.noFlyZones : [];
  for (const z of zones) {
    if (lon >= z.west && lon <= z.east && lat >= z.south && lat <= z.north) return z;
  }
  return null;
}

function _metersToLatDeg(m) { return m / 111320; }
function _metersToLonDeg(m, lat) { return m / (111320 * Math.max(0.2, Math.cos((lat * Math.PI) / 180))); }
function _inflateZoneRect(z, marginM = 25) {
  const latPad = _metersToLatDeg(marginM);
  const lonPad = _metersToLonDeg(marginM, (Number(z.south) + Number(z.north)) / 2);
  return { west: z.west - lonPad, east: z.east + lonPad, south: z.south - latPad, north: z.north + latPad };
}
function _pointInRect(lat, lon, r) {
  return lon >= r.west && lon <= r.east && lat >= r.south && lat <= r.north;
}
function _orient(ax, ay, bx, by, cx, cy) {
  const v = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  if (Math.abs(v) < 1e-12) return 0;
  return v > 0 ? 1 : -1;
}
function _onSegment(ax, ay, bx, by, cx, cy) {
  return Math.min(ax, cx) <= bx + 1e-12 && bx <= Math.max(ax, cx) + 1e-12 && Math.min(ay, cy) <= by + 1e-12 && by <= Math.max(ay, cy) + 1e-12;
}
function _segmentsIntersect(aLat, aLon, bLat, bLon, cLat, cLon, dLat, dLon) {
  // x=lon, y=lat
  const o1 = _orient(aLon, aLat, bLon, bLat, cLon, cLat);
  const o2 = _orient(aLon, aLat, bLon, bLat, dLon, dLat);
  const o3 = _orient(cLon, cLat, dLon, dLat, aLon, aLat);
  const o4 = _orient(cLon, cLat, dLon, dLat, bLon, bLat);
  if (o1 !== o2 && o3 !== o4) return true;
  if (o1 === 0 && _onSegment(aLon, aLat, cLon, cLat, bLon, bLat)) return true;
  if (o2 === 0 && _onSegment(aLon, aLat, dLon, dLat, bLon, bLat)) return true;
  if (o3 === 0 && _onSegment(cLon, cLat, aLon, aLat, dLon, dLat)) return true;
  if (o4 === 0 && _onSegment(cLon, cLat, bLon, bLat, dLon, dLat)) return true;
  return false;
}
function _segmentIntersectsRect(aLat, aLon, bLat, bLon, r) {
  if (_pointInRect(aLat, aLon, r) || _pointInRect(bLat, bLon, r)) return true;
  // rect edges
  const corners = [
    [r.south, r.west],
    [r.north, r.west],
    [r.north, r.east],
    [r.south, r.east],
  ];
  for (let i = 0; i < corners.length; i++) {
    const c1 = corners[i];
    const c2 = corners[(i + 1) % corners.length];
    if (_segmentsIntersect(aLat, aLon, bLat, bLon, c1[0], c1[1], c2[0], c2[1])) return true;
  }
  // Also handle case where segment passes through without touching edges in numeric edge cases: sample midpoint
  const midLat = (aLat + bLat) / 2;
  const midLon = (aLon + bLon) / 2;
  if (_pointInRect(midLat, midLon, r)) return true;
  return false;
}
function _segmentHitsAnyNoFlyZone(aLat, aLon, bLat, bLon, zones, marginM = 25) {
  for (const z of zones) {
    if (_segmentIntersectsRect(aLat, aLon, bLat, bLon, _inflateZoneRect(z, marginM))) return z;
  }
  return null;
}
function _nudgePointOutsideNoFlyZones(lat, lon, zones, marginM = 25) {
  let outLat = lat, outLon = lon;
  for (let iter = 0; iter < 10; iter++) {
    let moved = false;
    for (const z of zones) {
      const r = _inflateZoneRect(z, marginM);
      if (!_pointInRect(outLat, outLon, r)) continue;
      const dWest = Math.abs(outLon - r.west);
      const dEast = Math.abs(r.east - outLon);
      const dSouth = Math.abs(outLat - r.south);
      const dNorth = Math.abs(r.north - outLat);
      const minD = Math.min(dWest, dEast, dSouth, dNorth);
      const epsLat = _metersToLatDeg(1.5);
      const epsLon = _metersToLonDeg(1.5, outLat);
      if (minD === dWest) outLon = r.west - epsLon;
      else if (minD === dEast) outLon = r.east + epsLon;
      else if (minD === dSouth) outLat = r.south - epsLat;
      else outLat = r.north + epsLat;
      moved = true;
    }
    if (!moved) break;
  }
  return [outLat, outLon];
}

function _routeAroundNoFlyZones(startLat, startLon, endLat, endLon, zones, marginM = 25) {
  // If start/end are inside inflated no-fly margin, nudge them just outside so routing can escape.
  const [sLat0, sLon0] = _nudgePointOutsideNoFlyZones(startLat, startLon, zones, marginM);
  const [eLat0, eLon0] = _nudgePointOutsideNoFlyZones(endLat, endLon, zones, marginM);
  const sLat = sLat0, sLon = sLon0, eLat = eLat0, eLon = eLon0;

  // Fast path: direct route is clear.
  if (!_segmentHitsAnyNoFlyZone(sLat, sLon, eLat, eLon, zones, marginM)) {
    const out = [[startLat, startLon]];
    if (Math.abs(sLat-startLat)>1e-9 || Math.abs(sLon-startLon)>1e-9) out.push([sLat,sLon]);
    if (Math.abs(eLat-sLat)>1e-9 || Math.abs(eLon-sLon)>1e-9) out.push([eLat,eLon]);
    if (Math.abs(endLat-eLat)>1e-9 || Math.abs(endLon-eLon)>1e-9) out.push([endLat,endLon]);
    return out.length>=2 ? out : [[startLat,startLon],[endLat,endLon]];
  }

  // Visibility-graph routing around rectangular no-fly zones.
  // Nodes: start/end + inflated-rectangle corners/midpoints for each zone.
  const nodes = [];
  function addNode(lat, lon, allowInside = false) {
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) return -1;
    // Skip nodes inside any collision-inflated zone (except explicit start/end).
    if (!allowInside) {
      for (const z of zones) {
        if (_pointInRect(lat, lon, _inflateZoneRect(z, marginM))) return -1;
      }
    }
    for (let i = 0; i < nodes.length; i++) {
      if (haversineMeters(nodes[i][0], nodes[i][1], lat, lon) < 1) return i;
    }
    nodes.push([lat, lon]);
    return nodes.length - 1;
  }

  const startIdx = addNode(sLat, sLon, true);
  const endIdx = addNode(eLat, eLon, true);
  if (startIdx < 0 || endIdx < 0) return [[startLat, startLon], [endLat, endLon]];

  for (const z of zones) {
    const r = _inflateZoneRect(z, marginM + 12);
    const cand = [
      [r.north, r.west], [r.north, r.east], [r.south, r.east], [r.south, r.west],
      [r.north, (r.west + r.east) / 2], [r.south, (r.west + r.east) / 2],
      [(r.north + r.south) / 2, r.west], [(r.north + r.south) / 2, r.east],
    ];
    for (const [lat, lon] of cand) addNode(lat, lon);
  }

  // Build visibility edges.
  const adj = Array.from({ length: nodes.length }, () => []);
  for (let i = 0; i < nodes.length; i++) {
    for (let j = i + 1; j < nodes.length; j++) {
      const a = nodes[i], b = nodes[j];
      if (_segmentHitsAnyNoFlyZone(a[0], a[1], b[0], b[1], zones, marginM)) continue;
      const d = haversineMeters(a[0], a[1], b[0], b[1]);
      adj[i].push([j, d]);
      adj[j].push([i, d]);
    }
  }

  // Dijkstra.
  const dist = Array(nodes.length).fill(Infinity);
  const prev = Array(nodes.length).fill(-1);
  const used = Array(nodes.length).fill(false);
  dist[startIdx] = 0;
  for (let it = 0; it < nodes.length; it++) {
    let u = -1;
    let best = Infinity;
    for (let i = 0; i < nodes.length; i++) {
      if (!used[i] && dist[i] < best) { best = dist[i]; u = i; }
    }
    if (u === -1 || best === Infinity) break;
    if (u === endIdx) break;
    used[u] = true;
    for (const [v, w] of adj[u]) {
      const nd = dist[u] + w;
      if (nd < dist[v]) { dist[v] = nd; prev[v] = u; }
    }
  }

  if (!Number.isFinite(dist[endIdx])) return [[startLat, startLon], [endLat, endLon]];
  const pathPts = [];
  let cur = endIdx;
  while (cur !== -1) { pathPts.push(nodes[cur]); cur = prev[cur]; }
  pathPts.reverse();
  if (!pathPts.length) return [[startLat, startLon], [endLat, endLon]];
  // Ensure exact endpoints
  pathPts[0] = [sLat, sLon];
  pathPts[pathPts.length - 1] = [eLat, eLon];
  // Include original endpoints if we nudged them
  const out = [];
  out.push([startLat,startLon]);
  for (const p of pathPts) {
    const last = out[out.length-1];
    if (!last || Math.abs(last[0]-p[0])>1e-9 || Math.abs(last[1]-p[1])>1e-9) out.push(p);
  }
  const last = out[out.length-1];
  if (!last || Math.abs(last[0]-endLat)>1e-9 || Math.abs(last[1]-endLon)>1e-9) out.push([endLat,endLon]);
  return out;
}

function routeDroneAroundNoFlyZones(startLat, startLon, endLat, endLon) {
  const zones = Array.isArray(serverGameState.noFlyZones) ? serverGameState.noFlyZones : [];
  if (!zones.length) return [[startLon, startLat], [endLon, endLat]];
  const latLngPath = _routeAroundNoFlyZones(startLat, startLon, endLat, endLon, zones, 25);
  // simplify consecutive duplicates
  const out = [];
  for (const [lat, lon] of latLngPath) {
    const prev = out[out.length - 1];
    if (prev && Math.abs(prev[0] - lon) < 1e-9 && Math.abs(prev[1] - lat) < 1e-9) continue;
    out.push([lon, lat]);
  }
  return out.length >= 2 ? out : [[startLon, startLat], [endLon, endLat]];
}

function normalizeMineZone(input) {
  if (!input || typeof input !== 'object') return null;
  const west = Number(input.west);
  const south = Number(input.south);
  const east = Number(input.east);
  const north = Number(input.north);
  if (![west,south,east,north].every(Number.isFinite)) return null;
  if (east <= west || north <= south) return null;
  if (Math.abs(west) > 180 || Math.abs(east) > 180 || Math.abs(south) > 90 || Math.abs(north) > 90) return null;
  return {
    id: typeof input.id === 'string' && input.id ? input.id.slice(0, 80) : `mine_${Date.now().toString(36)}_${Math.random().toString(36).slice(2,8)}`,
    name: String(input.name || 'Mine Field').slice(0, 60),
    west, south, east, north,
    ownerPlayerId: typeof input.ownerPlayerId === 'string' ? input.ownerPlayerId.slice(0,80) : null,
    ownerName: typeof input.ownerName === 'string' ? input.ownerName.slice(0,60) : null,
    createdAt: input.createdAt || new Date().toISOString(),
  };
}

function mineZonesFile() {
  return path.join(config.mapObjectsDir, 'mine_zones.json');
}

function loadMineZones() {
  try {
    const file = mineZonesFile();
    if (!existsSync(file)) return [];
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const zones = Array.isArray(data.zones) ? data.zones.map(normalizeMineZone).filter(Boolean) : [];
    return zones;
  } catch {
    return [];
  }
}

function saveMineZones(zones) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = mineZonesFile();
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), zones }, null, 2));
  renameSync(tmp, file);
}

function persistMineZones() {
  saveMineZones(serverGameState.mineZones || []);
}

function normalizeObjectiveZone(input) {
  if (!input || typeof input !== 'object') return null;
  const west = Number(input.west);
  const south = Number(input.south);
  const east = Number(input.east);
  const north = Number(input.north);
  if (![west,south,east,north].every(Number.isFinite)) return null;
  if (east <= west || north <= south) return null;
  if (Math.abs(west) > 180 || Math.abs(east) > 180 || Math.abs(south) > 90 || Math.abs(north) > 90) return null;
  return {
    id: typeof input.id === 'string' && input.id ? input.id.slice(0, 80) : `obj_${Date.now().toString(36)}_${Math.random().toString(36).slice(2,8)}`,
    name: String(input.name || 'Objective Zone').slice(0, 60),
    west, south, east, north,
    ownerPlayerId: typeof input.ownerPlayerId === 'string' ? input.ownerPlayerId.slice(0,80) : null,
    ownerName: typeof input.ownerName === 'string' ? input.ownerName.slice(0,60) : null,
    createdAt: input.createdAt || new Date().toISOString(),
  };
}
function objectiveZonesFile() { return path.join(config.mapObjectsDir, 'objective_zones.json'); }
function loadObjectiveZones() {
  try {
    const file = objectiveZonesFile();
    if (!existsSync(file)) return [];
    const data = JSON.parse(readFileSync(file, 'utf8'));
    return Array.isArray(data.zones) ? data.zones.map(normalizeObjectiveZone).filter(Boolean) : [];
  } catch { return []; }
}
function saveObjectiveZones(zones) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = objectiveZonesFile();
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), zones }, null, 2));
  renameSync(tmp, file);
}
function persistObjectiveZones() { saveObjectiveZones(serverGameState.objectiveZones || []); }

function pruneGameState() {
  const now = Date.now();
  // Players are persisted to disk and may reconnect later; do not prune them from memory.
  for (const [id, d] of serverGameState.drones) {
    if (!d?.updatedAt || (now - d.updatedAt) > 15000) serverGameState.drones.delete(id);
  }
}

function gameStateSnapshot() {
  pruneGameState();
  return {
    npcs: serverGameState.npcs,
    objects: Array.isArray(serverGameState.objects) ? serverGameState.objects : [],
    drones: Array.from(serverGameState.drones.values()),
    players: Array.from(serverGameState.players.values()).map((p) => {
      const hasPos = hasValidPlayerPosition(p);
      return { ...p, lat: hasPos ? Number(p.lat) : null, lon: hasPos ? Number(p.lon) : null };
    }),
    noFlyZones: Array.isArray(serverGameState.noFlyZones) ? serverGameState.noFlyZones : [],
    mineZones: Array.isArray(serverGameState.mineZones) ? serverGameState.mineZones : [],
    objectiveZones: Array.isArray(serverGameState.objectiveZones) ? serverGameState.objectiveZones : [],
    ts: Date.now(),
  };
}

function loadRevealedMap(entityId = 'player') {
  try {
    const file = revealedMapFile(entityId);
    if (!existsSync(file)) return { entityId: safeEntityId(entityId), points: [] };
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const points = Array.isArray(data.points) ? data.points
      .map((p) => ({ lat: Number(p.lat), lon: Number(p.lon) }))
      .filter((p) => Number.isFinite(p.lat) && Number.isFinite(p.lon) && Math.abs(p.lat) <= 90 && Math.abs(p.lon) <= 180)
      : [];
    return { entityId: safeEntityId(entityId), points };
  } catch {
    return { entityId: safeEntityId(entityId), points: [] };
  }
}

function saveRevealedMap(points, entityId = 'player') {
  mkdirSync(config.revealedMapDir, { recursive: true });
  const file = revealedMapFile(entityId);
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, entityId: safeEntityId(entityId), updatedAt: new Date().toISOString(), points }, null, 2));
  renameSync(tmp, file);
}

function playerTrailFile() {
  return path.join(config.mapObjectsDir, 'player_trail.json');
}

function loadPlayerTrail() {
  try {
    const file = playerTrailFile();
    if (!existsSync(file)) return { points: [] };
    const data = JSON.parse(readFileSync(file, 'utf8'));
    const points = Array.isArray(data.points) ? data.points
      .map((p) => ({ lat: Number(p.lat), lon: Number(p.lon), t: Number(p.t) || null, heading: Number.isFinite(Number(p.heading)) ? Number(p.heading) : null }))
      .filter((p) => Number.isFinite(p.lat) && Number.isFinite(p.lon) && Math.abs(p.lat) <= 90 && Math.abs(p.lon) <= 180)
      : [];
    return { points };
  } catch {
    return { points: [] };
  }
}

function savePlayerTrail(points) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = playerTrailFile();
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), points }, null, 2));
  renameSync(tmp, file);
}

function mergeTrailPoints(existing, incoming, minMeters = 2) {
  const out = existing.slice();
  for (const p of incoming) {
    const lat = Number(p.lat), lon = Number(p.lon);
    if (!Number.isFinite(lat) || !Number.isFinite(lon)) continue;
    const last = out[out.length - 1];
    if (last) {
      const d = haversineMeters(last.lat, last.lon, lat, lon);
      if (d < minMeters) continue;
    }
    out.push({ lat, lon, t: Number(p.t) || Date.now(), heading: Number.isFinite(Number(p.heading)) ? Number(p.heading) : null });
    if (out.length > 20000) out.shift();
  }
  return out;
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

function hasValidGeoPosition(lat, lon) {
  if (lat === null || lat === undefined || lon === null || lon === undefined) return false;
  if (typeof lat === 'string' && lat.trim() === '') return false;
  if (typeof lon === 'string' && lon.trim() === '') return false;
  const la = Number(lat);
  const lo = Number(lon);
  if (!Number.isFinite(la) || !Number.isFinite(lo)) return false;
  if (la < -90 || la > 90 || lo < -180 || lo > 180) return false;
  if (la === 0 && lo === 0) return false;
  return true;
}

function hasValidPlayerPosition(p) {
  return !!p && hasValidGeoPosition(p.lat, p.lon);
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

let activeDrone = null; // currently selected/controlled drone
const activeDrones = new Map(); // droneId -> drone object
let activeDroneTelemetry = null;
let activeDronePose = null;
let controlSocket = null;
let controlSeq = 0;
let controlHeartbeatTimer = null;
let videoBridgeProcess = null;
const controlClients = new Set();

// Camera registry keyed by MAVLink identity (systemId:componentId).
// Populated from MAVLink camera messages sent by drone video_controls.py.
const cameraRegistry = new Map();
let cameraMavlinkSocket = null;

function cameraKey(systemId, componentId) {
  return `${Number(systemId)}:${Number(componentId)}`;
}

function findDroneBySystemId(systemId) {
  const sid = Number(systemId);
  for (const d of activeDrones.values()) {
    if ((Number(d.instance) + 1) === sid) return d;
  }
  return null;
}

function ensureCameraEntry(systemId, componentId) {
  const key = cameraKey(systemId, componentId);
  const now = new Date().toISOString();
  let entry = cameraRegistry.get(key);
  if (!entry) {
    entry = {
      key,
      systemId: Number(systemId),
      componentId: Number(componentId),
      droneId: null,
      instance: null,
      model: null,
      streamName: null,
      streamUri: null,
      streamId: null,
      streamType: null,
      resolutionH: null,
      resolutionV: null,
      framerate: null,
      bitrate: null,
      flags: null,
      hfov: null,
      rotation: null,
      cameraInformation: null,
      lastHeartbeatAt: null,
      lastSeenAt: now,
      status: 'seen',
    };
    cameraRegistry.set(key, entry);
  }
  const drone = findDroneBySystemId(systemId);
  if (drone) {
    entry.droneId = drone.droneId;
    entry.instance = drone.instance;
    entry.model = drone.model;
  }
  entry.lastSeenAt = now;
  return entry;
}

function pruneCameraRegistry() {
  const staleMs = Math.max(1000, Number(config.cameraStaleMs) || 15000);
  const now = Date.now();
  for (const [key, entry] of cameraRegistry.entries()) {
    const seen = Date.parse(entry.lastSeenAt || '') || 0;
    const age = now - seen;
    const drone = entry.droneId ? activeDrones.get(entry.droneId) : findDroneBySystemId(entry.systemId);
    if (!drone && age > staleMs) {
      cameraRegistry.delete(key);
      continue;
    }
    entry.status = age > staleMs ? 'stale' : 'active';
    if (drone) {
      entry.droneId = drone.droneId;
      entry.instance = drone.instance;
      entry.model = drone.model;
    }
  }
}

function getCameraRegistrySnapshot() {
  pruneCameraRegistry();
  return Array.from(cameraRegistry.values())
    .sort((a, b) => (a.systemId - b.systemId) || (a.componentId - b.componentId))
    .map((entry) => {
      const drone = entry.droneId ? activeDrones.get(entry.droneId) : findDroneBySystemId(entry.systemId);
      const instance = drone?.instance ?? entry.instance;
      return {
        ...entry,
        instance,
        droneId: drone?.droneId ?? entry.droneId ?? null,
        model: drone?.model ?? entry.model ?? null,
        video: instance != null ? {
          streamPath: `/api/video-stream?instance=${instance}`,
          bridgeHttpPort: 18080 + Number(instance),
          bridgeUdpPort: 15600 + Number(instance),
        } : null,
      };
    });
}

function handleCameraMavlinkFrame(frame) {
  if (!frame || !Number.isFinite(frame.msgId)) return;
  const sysid = Number(frame.sysId ?? frame.sysid);
  const compid = Number(frame.compId ?? frame.compid);
  if (!sysid || !compid) return;
  // Only camera component messages we care about.
  if (![mavlink.MAV_MSG_ID.HEARTBEAT, mavlink.MAV_MSG_ID.CAMERA_INFORMATION, mavlink.MAV_MSG_ID.VIDEO_STREAM_INFORMATION, mavlink.MAV_MSG_ID.VIDEO_STREAM_STATUS].includes(frame.msgId)) {
    return;
  }
  const entry = ensureCameraEntry(sysid, compid);
  if (frame.msgId === mavlink.MAV_MSG_ID.HEARTBEAT) {
    entry.lastHeartbeatAt = new Date().toISOString();
    // Only mark camera-ish heartbeats as camera source; video_controls uses MAV_TYPE_CAMERA but we don't decode full heartbeat here.
    // Keep as seen/active.
    return;
  }
  if (frame.msgId === mavlink.MAV_MSG_ID.CAMERA_INFORMATION) {
    const info = mavlink.parseCameraInformation(frame.payload);
    if (info) {
      entry.cameraInformation = info;
      entry.status = 'active';
    }
    return;
  }
  if (frame.msgId === mavlink.MAV_MSG_ID.VIDEO_STREAM_INFORMATION) {
    const info = mavlink.parseVideoStreamInformation(frame.payload);
    if (info) {
      entry.streamName = info.name || entry.streamName;
      entry.streamUri = info.uri || entry.streamUri;
      entry.streamId = info.streamId;
      entry.streamType = info.type;
      entry.resolutionH = info.resolutionH;
      entry.resolutionV = info.resolutionV;
      entry.framerate = info.framerate;
      entry.bitrate = info.bitrate;
      entry.flags = info.flags;
      entry.hfov = info.hfov;
      entry.rotation = info.rotation;
      entry.status = 'active';
      // If stream name carries drone id, associate opportunistically.
      if (!entry.droneId && info.name && activeDrones.has(info.name)) {
        const d = activeDrones.get(info.name);
        entry.droneId = d.droneId;
        entry.instance = d.instance;
        entry.model = d.model;
      }
    }
    return;
  }
  if (frame.msgId === mavlink.MAV_MSG_ID.VIDEO_STREAM_STATUS) {
    const info = mavlink.parseVideoStreamStatus(frame.payload);
    if (info) {
      entry.streamId = info.streamId;
      entry.resolutionH = info.resolutionH;
      entry.resolutionV = info.resolutionV;
      entry.framerate = info.framerate;
      entry.bitrate = info.bitrate;
      entry.flags = info.flags;
      entry.hfov = info.hfov;
      entry.rotation = info.rotation;
      entry.status = 'active';
    }
  }
}

function startCameraMavlinkListener() {
  if (cameraMavlinkSocket) return;
  if (!Number.isFinite(config.cameraMavlinkPort) || config.cameraMavlinkPort <= 0) {
    console.warn('[smdr] camera MAVLink listener disabled (invalid port)');
    return;
  }
  const sock = dgram.createSocket('udp4');
  sock.on('error', (err) => {
    console.warn('[smdr] camera MAVLink socket error:', err.message);
  });
  sock.on('message', (msg) => {
    try {
      const frames = mavlink.decodeFrames(msg);
      for (const frame of frames) handleCameraMavlinkFrame(frame);
    } catch (err) {
      console.warn('[smdr] camera MAVLink parse error:', err.message);
    }
  });
  sock.bind(config.cameraMavlinkPort, '0.0.0.0', () => {
    console.log(`[smdr] camera MAVLink listener on udp://0.0.0.0:${config.cameraMavlinkPort}`);
  });
  cameraMavlinkSocket = sock;
}

function stopCameraMavlinkListener() {
  if (!cameraMavlinkSocket) return;
  try { cameraMavlinkSocket.close(); } catch {}
  cameraMavlinkSocket = null;
}

// Global event-log chat (used when no active drone/PX4 shell connection).
const chatClients = new Set(); // SSE response objects
let chatNextId = 1;
const chatHistory = []; // {id, at, name, text}
const CHAT_HISTORY_MAX = 200;

function broadcastChat(msg) {
  chatHistory.push(msg);
  while (chatHistory.length > CHAT_HISTORY_MAX) chatHistory.shift();
  const data = `data: ${JSON.stringify(msg)}\n\n`;
  for (const res of chatClients) {
    try { res.write(data); } catch { try { chatClients.delete(res); } catch {} }
  }
}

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
  sendControlMavlinkToPort(msgId, payload, activeDrone.mavlinkCommandPort, { preferTelemetrySocket: true });
}

function sendControlMavlinkToPort(msgId, payload, port, opts = {}) {
  if (!activeDrone || !port) return;
  const frame = mavlink.encodeFrame(msgId, payload, 255, 0, controlSeq & 0xff);
  controlSeq = (controlSeq + 1) & 0xff;
  const preferTelemetrySocket = opts.preferTelemetrySocket !== false;
  if (!controlSocket) {
    controlSocket = dgram.createSocket('udp4');
    try { controlSocket.bind(0); } catch {}
  }
  // For the DM link, prefer telemetry client's socket so PX4 streams to the port we're already bound to.
  // For other links (e.g. primary QGC link), use controlSocket to avoid confusing the DM link's reply port.
  const useSock = (preferTelemetrySocket && activeDroneTelemetry?.socket) ? activeDroneTelemetry.socket : controlSocket;
  try { useSock.send(frame, 0, frame.length, port, '127.0.0.1'); } catch (e) { console.warn('[smdr] mavlink send failed:', e.message); }
}

function startControlHeartbeat() {
  stopControlHeartbeat();
  controlHeartbeatTimer = setInterval(() => {
    try {
      sendControlMavlink(mavlink.MAV_MSG_ID.HEARTBEAT, mavlink.buildHeartbeat(255, 0));
      // Also heartbeat on PX4's primary GCS MAVLink link so PX4 preflight sees a GCS
      // even if the DM link is unavailable/misconfigured.
      if (activeDrone?.mavlinkPrimaryCommandPort) {
        sendControlMavlinkToPort(mavlink.MAV_MSG_ID.HEARTBEAT, mavlink.buildHeartbeat(255, 0), activeDrone.mavlinkPrimaryCommandPort, { preferTelemetrySocket: false });
      }
    } catch {}
  }, 1000);
}

async function sendPx4ShellCommand(command, { droneId = null, timeoutMs = 2500 } = {}) {
  const drone = droneId ? activeDrones.get(String(droneId)) : activeDrone;
  if (!drone) throw new Error(droneId ? `Drone not found: ${droneId}` : 'No active drone');
  const port = 9999 + Number(drone.instance) * 10;
  const payload = String(command || '').endsWith('\n') ? String(command) : `${String(command)}\n`;
  const output = await new Promise((resolve, reject) => {
    const socket = net.createConnection({ host: '127.0.0.1', port }, () => {
      // Write command but keep socket open briefly to capture response.
      socket.write(payload, 'utf8');
    });
    let buf = '';
    const timer = setTimeout(() => {
      try { socket.destroy(); } catch {}
      resolve(buf);
    }, Math.max(300, Number(timeoutMs) || 2500));
    socket.on('data', (chunk) => {
      buf += chunk.toString('utf8');
      // Keep last 16KB to avoid runaway output.
      if (buf.length > 16000) buf = buf.slice(-16000);
      // If prompt-like output appears, finish early.
      if (/(nsh>|pxh>|# |> \$ )\s*$/.test(buf)) {
        clearTimeout(timer);
        try { socket.end(); } catch { try { socket.destroy(); } catch {} }
        resolve(buf);
      }
    });
    socket.on('close', () => { clearTimeout(timer); resolve(buf); });
    socket.on('error', (error) => { clearTimeout(timer); reject(new Error(`PX4 command failed on 127.0.0.1:${port}: ${error.message}`)); });
  });
  return {
    ok: true,
    droneId: drone.droneId,
    instance: drone.instance,
    port,
    command: String(command || ''),
    output: String(output || '').replace(/\r\n/g, '\n'),
  };
}

function stopControlHeartbeat() {
  if (controlHeartbeatTimer) { clearInterval(controlHeartbeatTimer); controlHeartbeatTimer = null; }
}

function stopVideoBridge() {
  if (videoBridgeProcess) {
    try { videoBridgeProcess.kill('SIGKILL'); } catch {}
    videoBridgeProcess = null;
  }
}

function startVideoBridge(instance) {
  stopVideoBridge();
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

async function stopSimulation() {
  const stopped = { gazebo: false, drone: false, walkers: 0, telemetry: false, video: false };

  stopControlHeartbeat();
  stopVideoBridge();
  stopped.video = true;

  if (activeDroneTelemetry) {
    try { activeDroneTelemetry.stop(); } catch {}
    activeDroneTelemetry = null;
    stopped.telemetry = true;
  }
  if (controlSocket) {
    try { controlSocket.close(); } catch {}
    controlSocket = null;
  }

  const droneName = activeDrone?.droneId ? `simulator-drone-${activeDrone.instance}` : null;
  if (droneName) {
    await stopAndRemoveContainer(droneName);
    stopped.drone = true;
  }

  // Remove walker containers associated with sim sessions (best effort)
  try {
    const out = await runDocker(['ps', '-a', '--filter', 'name=^/simulator-walker-', '--format', '{{.Names}}'], { timeoutMs: 10000 });
    const names = out.split(/\r?\n/).map(s => s.trim()).filter(Boolean);
    for (const n of names) { await stopAndRemoveContainer(n); stopped.walkers++; }
  } catch {}

  // Stop gazebo container
  try {
    await runDocker(['stop', '-t', '5', config.gazeboContainerName], { timeoutMs: 20000 });
    stopped.gazebo = true;
  } catch (e) {
    if (!/No such container|is not running/i.test(e.message || '')) console.warn('[smdr] stop gazebo:', e.message);
  }
  try {
    await runDocker(['rm', '-f', config.gazeboContainerName], { timeoutMs: 20000 });
  } catch (e) {
    if (!/No such container|already in progress|removal of container/i.test(e.message || '')) console.warn('[smdr] rm gazebo:', e.message);
  }

  activeDrones.clear();
  cameraRegistry.clear();
  activeDrone = null;
  activeDronePose = null;
  controlSeq = 0;

  return stopped;
}

function getControlStatus() {
  if (!activeDrone) return { active: false };
  const telemetry = activeDroneTelemetry;
  return {
    active: true,
    droneId: activeDrone.droneId,
    instance: activeDrone.instance,
    model: activeDrone.model,
    videoHttpPort: 18080 + activeDrone.instance,
    videoPath: `/api/video-stream?instance=${activeDrone.instance}`,
    pose: activeDronePose,
    worldName: activeDrone.worldName || null,
    worldPath: activeDrone.worldPath || null,
    armed: telemetry ? !!telemetry.armed : false,
    systemStatus: telemetry?.systemStatus ?? null,
  };
}

async function startActiveDroneTelemetry(drone) {
  if (activeDroneTelemetry) { try { activeDroneTelemetry.stop(); } catch {} activeDroneTelemetry = null; }
  const telemetry = new Px4Telemetry({
    droneId: drone.droneId,
    targetSystemId: drone.instance + 1,
    commandPort: drone.mavlinkCommandPort,
    receivePort: drone.mavlinkReceivePort,
    host: '127.0.0.1',
  });
  telemetry.onLog = (msg) => console.log(`[smdr-telemetry:${drone.droneId}] ${msg}`);
  telemetry.onPosition = (pos) => {
    // Convert GPS to local using world georef if available.
    try {
      const worlds = scanWorldFootprints();
      const world = worlds.find(w => w.name === drone.worldName || w.path === drone.worldPath);
      let local = null;
      if (world && world.georef && Number.isFinite(pos.lat) && Number.isFinite(pos.lon)) {
        local = gpsToLocal(world.georef, pos.lat, pos.lon);
      }
      activeDronePose = {
        x: local ? local.x : activeDronePose?.x ?? null,
        y: local ? local.y : activeDronePose?.y ?? null,
        z: Number.isFinite(pos.relativeAlt) ? pos.relativeAlt : (Number.isFinite(pos.alt) ? pos.alt : activeDronePose?.z ?? null),
        lat: pos.lat, lon: pos.lon,
        heading: Number.isFinite(pos.hdg) ? pos.hdg : (activeDronePose?.heading ?? 0),
        updatedAt: new Date().toISOString(),
      };
    } catch {}
  };
  await telemetry.start();
  activeDroneTelemetry = telemetry;
  console.log(`[smdr] telemetry client started for ${drone.droneId}`);
}

const TERRAIN_GENERATOR_URL = process.env.TERRAIN_GENERATOR_URL || 'http://127.0.0.1:8080';
const generateWorldJobs = new Map(); // id -> job

async function getTerrainGeneratorStatus(timeoutMs = 2000) {
  const url = `${TERRAIN_GENERATOR_URL}/task-status`;
  try {
    const resp = await fetch(url, { signal: AbortSignal.timeout(timeoutMs) });
    // Any HTTP response means the service is reachable.
    return { available: resp.ok, url: TERRAIN_GENERATOR_URL, status: resp.status };
  } catch (error) {
    return { available: false, url: TERRAIN_GENERATOR_URL, error: error?.name === 'TimeoutError' ? 'timeout' : (error?.message || String(error)) };
  }
}

const KNOWN_REGION_BBOXES = {
  finland: { minLat: 59.45, minLon: 19.08, maxLat: 70.09, maxLon: 31.59 },
};

function inferRegionIdFromPbf(filename) {
  // finland-261227.osm.pbf -> finland
  const base = filename.replace(/\.osm\.pbf$/i, '');
  // drop trailing date/version-like suffix (e.g. -261227, -latest, -20240101)
  const m = base.match(/^(.*?)(?:-\d{6,8}|-latest)?$/i);
  return (m && m[1] ? m[1] : base).toLowerCase();
}

function listLocalOsrmRegions() {
  const dir = config.osrmMapsDir;
  if (!dir || !existsSync(dir)) return [];
  try {
    const files = readdirSync(dir).filter((f) => f.toLowerCase().endsWith('.osm.pbf')).sort();
    const byId = new Map();
    for (const pbf of files) {
      const id = inferRegionIdFromPbf(pbf);
      if (!byId.has(id)) {
        const bbox = KNOWN_REGION_BBOXES[id] || null;
        byId.set(id, { id, name: id.replace(/[-_]+/g, ' ').replace(/\b\w/g, (c) => c.toUpperCase()), pbfFiles: [], bbox });
      }
      byId.get(id).pbfFiles.push(pbf);
    }
    return Array.from(byId.values());
  } catch {
    return [];
  }
}

async function getLocalOsrmStatus(timeoutMs = 2000) {
  const regions = listLocalOsrmRegions();
  const url = config.osrmLocalUrl;
  // OSRM-routed doesn't have a dedicated /health endpoint; a cheap route query proves it's up.
  // Use Oulu coords (inside the Finland dataset) as probe.
  const probe = `${url}/route/v1/driving/24.941,60.173;24.942,60.174?overview=false`;
  try {
    const resp = await fetch(probe, { signal: AbortSignal.timeout(timeoutMs), headers: { 'accept': 'application/json' } });
    let body = null;
    try { body = await resp.json(); } catch {}
    const running = resp.ok && body && typeof body.code === 'string';
    return { running: Boolean(running), url, proxyBase: config.osrmLocalProxyBase, regions, status: resp.status, code: body?.code || null };
  } catch (error) {
    return { running: false, url, proxyBase: config.osrmLocalProxyBase, regions, error: error?.name === 'TimeoutError' ? 'timeout' : (error?.message || String(error)) };
  }
}

function long2tile(lon, zoom) { return Math.floor((lon + 180) / 360 * Math.pow(2, zoom)); }
function lat2tile(lat, zoom) { return Math.floor((1 - Math.log(Math.tan(lat * Math.PI / 180) + 1 / Math.cos(lat * Math.PI / 180)) / Math.PI) / 2 * Math.pow(2, zoom)); }
function tile2long(x, z) { return x / Math.pow(2, z) * 360 - 180; }
function tile2lat(y, z) { const n = Math.PI - 2 * Math.PI * y / Math.pow(2, z); return 180 / Math.PI * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n))); }
function getTileRect(x, y, zoom) { return [[tile2long(x,zoom),tile2lat(y+1,zoom)],[tile2long(x+1,zoom),tile2lat(y+1,zoom)],[tile2long(x+1,zoom),tile2lat(y,zoom)],[tile2long(x,zoom),tile2lat(y,zoom)],[tile2long(x,zoom),tile2lat(y+1,zoom)]]; }
function ringBbox(r){ let minX=Infinity,minY=Infinity,maxX=-Infinity,maxY=-Infinity; for(const p of r){minX=Math.min(minX,p[0]);maxX=Math.max(maxX,p[0]);minY=Math.min(minY,p[1]);maxY=Math.max(maxY,p[1]);} return {minX,minY,maxX,maxY}; }
function bboxDisjoint(a,b){ const A=ringBbox(a),B=ringBbox(b); return A.maxX < B.minX || A.minX > B.maxX || A.maxY < B.minY || A.minY > B.maxY; }
function getTilesForBounds(bounds, zoomLevel) {
  const { west, south, east, north } = bounds;
  const coords = [[west,south],[east,south],[east,north],[west,north],[west,south]];
  const TY = lat2tile(north, zoomLevel);
  const BY = lat2tile(south, zoomLevel);
  const LX = long2tile(west, zoomLevel);
  const RX = long2tile(east, zoomLevel);
  const tiles = [];
  for (let y = TY; y <= BY; y++) {
    for (let x = LX; x <= RX; x++) {
      const tileRect = getTileRect(x, y, zoomLevel);
      if (!bboxDisjoint(tileRect, coords)) tiles.push({ x, y, z: zoomLevel });
    }
  }
  return { tiles, polygonCoords: coords };
}

async function runGenerateWorldJob(jobId, opts) {
  const job = generateWorldJobs.get(jobId);
  if (!job) return;
  const { bounds, mapName, mapboxApiKey = '' } = opts;
  const zoomLevel = 17;
  const source = 'https://mt0.google.com/vt?lyrs=s&x={x}&s=&y={y}&z={z}';
  const gazeboVersion = 'harmonic';
  const targetHeightmapSize = 'auto';
  const outputFile = '{z}/{x}/{y}.png';
  const timestamp = Date.now().toString();
  const { tiles, polygonCoords } = getTilesForBounds(bounds, zoomLevel);
  const centerLon = (bounds.west + bounds.east) / 2;
  const centerLat = (bounds.south + bounds.north) / 2;
  job.total = tiles.length;
  job.progress = 0;
  job.status = 'running';
  job.message = `Starting generation (${tiles.length} tiles)...`;
  try {
    // quick reachability check
    try {
      const ping = await fetch(`${TERRAIN_GENERATOR_URL}/task-status`, { signal: AbortSignal.timeout(3000) });
      void ping;
    } catch (err) {
      throw new Error(`Cannot reach terrain-generator service at ${TERRAIN_GENERATOR_URL}. Make sure gazebo-terrain-generator is running (docker compose up -d gazebo-terrain-generator).`);
    }

    const startData = new FormData();
    startData.append('maxZoom', String(zoomLevel));
    startData.append('mapName', mapName);
    startData.append('outputFile', outputFile);
    startData.append('timestamp', timestamp);
    startData.append('polygonVertices', JSON.stringify(polygonCoords));
    startData.append('launchLocation', `${centerLon},${centerLat}`);
    startData.append('includeBuildings', 'true');
    startData.append('includeHelipad', 'false');
    startData.append('helipadHeight', '0');
    startData.append('gazeboVersion', gazeboVersion);
    startData.append('source', source);
    const startResp = await fetch(`${TERRAIN_GENERATOR_URL}/start-download`, { method: 'POST', body: startData });
    const startResult = await startResp.json().catch(() => ({}));
    if (!startResp.ok || startResult.code !== 200) throw new Error(startResult.message || `start-download failed (${startResp.status})`);

    let completed = 0;
    const concurrency = 6;
    let idx = 0;
    async function worker() {
      while (idx < tiles.length) {
        const tile = tiles[idx++];
        const td = new FormData();
        td.append('x', String(tile.x)); td.append('y', String(tile.y)); td.append('z', String(tile.z));
        td.append('mapName', mapName); td.append('source', source); td.append('mapboxApiKey', mapboxApiKey || '');
        try {
          const resp = await fetch(`${TERRAIN_GENERATOR_URL}/download-tile`, { method: 'POST', body: td });
          await resp.json().catch(() => ({}));
        } catch {}
        completed++;
        job.progress = completed;
        job.message = `Downloaded tiles ${completed}/${tiles.length}...`;
      }
    }
    await Promise.all(Array.from({ length: Math.min(concurrency, tiles.length || 1) }, () => worker()));

    job.message = 'Building Gazebo world...';
    const endData = new FormData();
    endData.append('mapName', mapName);
    endData.append('maxZoom', String(zoomLevel));
    endData.append('polygonVertices', JSON.stringify(polygonCoords));
    endData.append('includeBuildings', 'true');
    endData.append('includeHelipad', 'false');
    endData.append('helipadHeight', '0');
    endData.append('gazeboVersion', gazeboVersion);
    endData.append('targetHeightmapSize', targetHeightmapSize);
    endData.append('mapboxApiKey', mapboxApiKey || '');
    const endResp = await fetch(`${TERRAIN_GENERATOR_URL}/end-download`, { method: 'POST', body: endData });
    const endResult = await endResp.json().catch(() => ({}));
    if (!endResp.ok || endResult.code !== 200) throw new Error(endResult.message || `end-download failed (${endResp.status})`);

    // Poll generator task status until complete
    for (let i = 0; i < 600; i++) {
      await new Promise(r => setTimeout(r, 1000));
      let st;
      try {
        const r = await fetch(`${TERRAIN_GENERATOR_URL}/task-status`);
        st = await r.json();
      } catch { continue; }
      const s = st?.message?.status || st?.status;
      const msgs = st?.message?.messages;
      if (Array.isArray(msgs) && msgs.length) job.message = String(msgs[msgs.length - 1]);
      if (s === 'failed') {
        const errMsg = (Array.isArray(msgs) && msgs.filter(Boolean).join(' ')) || st?.error || 'Generation failed';
        throw new Error(errMsg);
      }
      if (s === 'completed') {
        job.status = 'completed';
        job.message = `World "${mapName}" generated and installed to simulator assets.`;
        job.worldName = mapName;
        return;
      }
    }
    throw new Error('Timed out waiting for terrain generation');
  } catch (e) {
    job.status = 'failed';
    job.error = e.message;
    job.message = e.message;
  }
}

// -----------------------------
// Multiplayer WebSocket + server-authoritative movement
// -----------------------------

const wsClients = new Set(); // { ws, playerId }

function wsSend(ws, obj) {
  try {
    if (!ws || ws.socket?.destroyed) return;
    const data = Buffer.from(JSON.stringify(obj));
    let header;
    if (data.length < 126) header = Buffer.from([0x81, data.length]);
    else if (data.length < 65536) { header = Buffer.alloc(4); header[0]=0x81; header[1]=126; header.writeUInt16BE(data.length,2); }
    else { header = Buffer.alloc(10); header[0]=0x81; header[1]=127; header.writeBigUInt64BE(BigInt(data.length),2); }
    ws.socket.write(Buffer.concat([header, data]));
  } catch {}
}

function wsBroadcast(obj) {
  const msg = JSON.stringify(obj);
  for (const c of wsClients) {
    try {
      if (!c.ws || c.ws.socket?.destroyed) { wsClients.delete(c); continue; }
      const data = Buffer.from(msg);
      let header;
      if (data.length < 126) header = Buffer.from([0x81, data.length]);
      else if (data.length < 65536) { header = Buffer.alloc(4); header[0]=0x81; header[1]=126; header.writeUInt16BE(data.length,2); }
      else { header = Buffer.alloc(10); header[0]=0x81; header[1]=127; header.writeBigUInt64BE(BigInt(data.length),2); }
      c.ws.socket.write(Buffer.concat([header, data]));
    } catch { wsClients.delete(c); }
  }
}

function wsBroadcastState() {
  wsBroadcast({ type: 'state', ...gameStateSnapshot() });
}

function parseWsFrames(buffer, onMessage) {
  // returns remaining buffer
  let off = 0;
  while (off + 2 <= buffer.length) {
    const b0 = buffer[off];
    const b1 = buffer[off + 1];
    const fin = (b0 & 0x80) !== 0;
    const opcode = b0 & 0x0f;
    const masked = (b1 & 0x80) !== 0;
    let len = b1 & 0x7f;
    let pos = off + 2;
    if (len === 126) { if (buffer.length < pos + 2) break; len = buffer.readUInt16BE(pos); pos += 2; }
    else if (len === 127) { if (buffer.length < pos + 8) break; const big = buffer.readBigUInt64BE(pos); len = Number(big); pos += 8; }
    let mask = null;
    if (masked) { if (buffer.length < pos + 4) break; mask = buffer.slice(pos, pos + 4); pos += 4; }
    if (buffer.length < pos + len) break;
    let payload = buffer.slice(pos, pos + len);
    if (mask) { const out = Buffer.allocUnsafe(payload.length); for (let i=0;i<payload.length;i++) out[i]=payload[i]^mask[i%4]; payload = out; }
    off = pos + len;
    if (opcode === 0x8) { onMessage({ type: 'close' }); continue; }
    if (opcode === 0x9) { onMessage({ type: 'ping', payload }); continue; }
    if (opcode === 0xA) { continue; }
    if (!fin) continue; // ignore fragmented (unlikely for our small messages)
    if (opcode === 0x1) {
      try { onMessage({ type: 'text', data: JSON.parse(payload.toString('utf8')) }); } catch {}
    }
  }
  return buffer.slice(off);
}

async function fetchOsrmRoute(startLat, startLon, endLat, endLon) {
  // Prefer local OSRM container (same network/host) when available; fall back to public upstream.
  const start = `${startLon},${startLat}`;
  const end = `${endLon},${endLat}`;
  // Public upstream (routing.openstreetmap.de) uses /routed-foot/... prefix; local osrm-routed does not.
  const localPath = `/route/v1/driving/${start};${end}?overview=full&geometries=geojson`;
  const publicPath = `/routed-foot/route/v1/driving/${start};${end}?overview=full&geometries=geojson`;

  async function tryFetch(base, path, timeoutMs, label) {
    const controller = new AbortController();
    const timer = setTimeout(() => { try { controller.abort(); } catch {} }, timeoutMs);
    try {
      const res = await fetch(`${base}${path}`, { signal: controller.signal, headers: { 'accept': 'application/json' } });
      if (!res.ok) throw new Error(`${label} ${res.status}`);
      const data = await res.json();
      const coords = data?.routes?.[0]?.geometry?.coordinates;
      if (!Array.isArray(coords) || coords.length < 2) throw new Error(`${label}: no route`);
      return coords.map((c) => [Number(c[0]), Number(c[1])]); // [lon,lat]
    } finally {
      clearTimeout(timer);
    }
  }

  if (config.osrmLocalUrl) {
    try { return await tryFetch(config.osrmLocalUrl, localPath, 4000, 'Local OSRM'); } catch (e) {
      // fall through to public upstream
    }
  }
  return await tryFetch(config.osrmUpstream, publicPath, 10000, 'OSRM');
}

async function fetchOsrmNearest(lat, lon) {
  const point = `${lon},${lat}`;
  const localPath = `/nearest/v1/driving/${point}?number=1`;
  const publicPath = `/routed-foot/nearest/v1/driving/${point}?number=1`;

  async function tryFetch(base, path, timeoutMs, label) {
    const controller = new AbortController();
    const timer = setTimeout(() => { try { controller.abort(); } catch {} }, timeoutMs);
    try {
      const res = await fetch(`${base}${path}`, { signal: controller.signal, headers: { 'accept': 'application/json' } });
      if (!res.ok) throw new Error(`${label} ${res.status}`);
      const data = await res.json();
      const loc = data?.waypoints?.[0]?.location;
      if (!Array.isArray(loc) || loc.length < 2) throw new Error(`${label}: no nearest point`);
      const nlon = Number(loc[0]); const nlat = Number(loc[1]);
      if (!hasValidGeoPosition(nlat, nlon)) throw new Error(`${label}: invalid nearest point`);
      return { lat: nlat, lon: nlon };
    } finally {
      clearTimeout(timer);
    }
  }

  if (config.osrmLocalUrl) {
    try { return await tryFetch(config.osrmLocalUrl, localPath, 3000, 'Local OSRM nearest'); } catch (e) {
      // fall through to public upstream
    }
  }
  return await tryFetch(config.osrmUpstream, publicPath, 8000, 'OSRM nearest');
}

function ensurePlayer(playerId) {
  let p = serverGameState.players.get(playerId);
  if (!p) {
    const num = nextPlayerNum++;
    p = {
      id: playerId,
      playerNum: num,
      name: `Player ${num}`,
      lat: null, lon: null, heading: null,
      routeCoords: [], // [lon,lat][]
      target: null,
      speedMps: 20,
      updatedAt: Date.now(),
    };
    serverGameState.players.set(playerId, p);
  }
  return p;
}

function normalizeDrone(dr) {
  if (!dr) return null;
  return {
    id: dr.id,
    kind: dr.kind || 'drone',
    name: dr.name || dr.id,
    lat: dr.lat, lon: dr.lon,
    heading: Number.isFinite(dr.heading) ? dr.heading : null,
    ownerPlayerId: dr.ownerPlayerId || null,
    ownerName: dr.ownerName || null,
    routeCoords: Array.isArray(dr.routeCoords) ? dr.routeCoords : [],
    target: dr.target || null,
    speedMps: Number.isFinite(dr.speedMps) ? dr.speedMps : 15,
    moving: !!dr.moving,
    updatedAt: dr.updatedAt || Date.now(),
  };
}

function ensureDrone(id, ownerPlayerId, ownerName) {
  let d = serverGameState.drones.get(id);
  if (!d) {
    d = { id, kind:'drone', name:id, lat:null, lon:null, heading:null, ownerPlayerId: ownerPlayerId||null, ownerName: ownerName||null, routeCoords:[], target:null, speedMps:15, moving:false, updatedAt:Date.now() };
    serverGameState.drones.set(id, d);
  }
  return d;
}

async function startPlayerMove(playerId, destLat, destLon) {
  const p = ensurePlayer(playerId);
  if (!hasValidPlayerPosition(p)) throw new Error('Player position not set');
  if (!hasValidGeoPosition(destLat, destLon)) throw new Error('Invalid destination');
  if (haversineMeters(p.lat, p.lon, destLat, destLon) > 5000) throw new Error('Destination too far (max 5 km).');
  let coords;
  let routedDestLat = destLat;
  let routedDestLon = destLon;
  try {
    coords = await fetchOsrmRoute(p.lat, p.lon, destLat, destLon);
    // If routing ends far from the requested point (unroutable target like lake/building),
    // keep the requested point as display target and end movement at the routable route end.
    const last = coords[coords.length - 1];
    if (Array.isArray(last) && last.length >= 2) {
      const endLon = Number(last[0]);
      const endLat = Number(last[1]);
      if (Number.isFinite(endLat) && Number.isFinite(endLon) && haversineMeters(endLat, endLon, destLat, destLon) > 15) {
        routedDestLat = endLat;
        routedDestLon = endLon;
      }
    }
  } catch (e) {
    // If destination is not routable (e.g. lake/building interior), route to nearest routable point
    // and keep the original clicked destination as the target (frontend draws a dashed tail).
    try {
      const snapped = await fetchOsrmNearest(destLat, destLon);
      coords = await fetchOsrmRoute(p.lat, p.lon, snapped.lat, snapped.lon);
      routedDestLat = snapped.lat;
      routedDestLon = snapped.lon;
    } catch (e2) {
      // fallback to straight line
      coords = [[p.lon, p.lat], [destLon, destLat]];
      routedDestLat = destLat;
      routedDestLon = destLon;
    }
  }
  // ensure starts at current pos
  coords[0] = [p.lon, p.lat];
  coords[coords.length - 1] = [routedDestLon, routedDestLat];
  p.routeCoords = coords;
  p.target = { lat: destLat, lon: destLon }; // original clicked destination
  p.updatedAt = Date.now();
  wsBroadcast({ type: 'player_route', playerId: p.id, routeCoords: p.routeCoords, target: p.target });
  wsBroadcastState();
  return p;
}

async function startDroneMove(droneId, destLat, destLon, speedMps, meta = {}) {
  const d = ensureDrone(droneId, meta.ownerPlayerId, meta.ownerName);
  if (hasValidGeoPosition(meta.lat, meta.lon)) { d.lat = Number(meta.lat); d.lon = Number(meta.lon); }
  if (meta.name) d.name = String(meta.name).slice(0, 60);
  if (meta.kind) d.kind = String(meta.kind).slice(0, 40);
  if (meta.ownerPlayerId) d.ownerPlayerId = String(meta.ownerPlayerId).slice(0, 80);
  if (meta.ownerName) d.ownerName = String(meta.ownerName).slice(0, 60);
  if (Number.isFinite(speedMps) && speedMps > 0) d.speedMps = speedMps;
  if (!hasValidGeoPosition(d.lat, d.lon)) throw new Error('Drone position not set');
  if (haversineMeters(d.lat, d.lon, destLat, destLon) > 5000) throw new Error('Destination too far (max 5 km).');
  const zones = Array.isArray(serverGameState.noFlyZones) ? serverGameState.noFlyZones : [];
  const isDronecar = String(d.kind || meta.kind || '').toLowerCase() === 'dronecar' || String(d.id || '').startsWith('dronecar-');
  let safeDestLat = destLat;
  let safeDestLon = destLon;
  let coords;
  if (isDronecar) {
    // Dronecar moves like player (road/path routing) but faster (10x player speed).
    d.speedMps = 200;
    try {
      coords = await fetchOsrmRoute(d.lat, d.lon, destLat, destLon);
    } catch (e) {
      coords = [[d.lon, d.lat], [destLon, destLat]];
    }
    coords[0] = [d.lon, d.lat];
    coords[coords.length - 1] = [destLon, destLat];
  } else {
    // If destination is inside (or too close to) a no-fly zone, snap to closest safe point.
    if (pointInNoFlyZone(destLat, destLon) || _segmentHitsAnyNoFlyZone(destLat, destLon, destLat, destLon, zones, 25)) {
      [safeDestLat, safeDestLon] = _nudgePointOutsideNoFlyZones(destLat, destLon, zones, 25);
    }
    // Drones fly straight line but must not cross no-fly zones.
    coords = routeDroneAroundNoFlyZones(d.lat, d.lon, safeDestLat, safeDestLon);
    // Ensure exact destination and reject if no safe route could be found.
    if (coords.length >= 2) {
      for (let i = 0; i < coords.length - 1; i++) {
        const a = coords[i], b = coords[i + 1];
        if (_segmentHitsAnyNoFlyZone(a[1], a[0], b[1], b[0], zones, 25)) {
          throw new Error('No safe drone route found around no-fly zone(s).');
        }
      }
      coords[coords.length - 1] = [safeDestLon, safeDestLat];
    }
  }
  d.routeCoords = coords;
  d.target = { lat: isDronecar ? destLat : safeDestLat, lon: isDronecar ? destLon : safeDestLon };
  d.moving = Array.isArray(coords) && coords.length >= 2;
  d.updatedAt = Date.now();
  console.log('[smdr-drone] move start', { droneId: d.id, from: { lat: d.lat, lon: d.lon }, to: d.target, requested: { lat: destLat, lon: destLon }, routePts: d.routeCoords.length, speedMps: d.speedMps, moving: d.moving, zones: zones.length, kind: d.kind });
  wsBroadcast({ type: 'drone_route', droneId: d.id, routeCoords: d.routeCoords, target: d.target, ownerPlayerId: d.ownerPlayerId });
  wsBroadcastState();
  return d;
}

function stopDroneMove(droneId) {
  const d = serverGameState.drones.get(droneId);
  if (!d) return;
  d.routeCoords = [];
  d.target = null;
  d.moving = false;
  d.updatedAt = Date.now();
  wsBroadcast({ type: 'drone_route', droneId: d.id, routeCoords: [], target: null, ownerPlayerId: d.ownerPlayerId });
  wsBroadcastState();
}

function tickMovement(dtSec) {
  let changed = false;
  // players
  for (const p of serverGameState.players.values()) {
    const coords = Array.isArray(p.routeCoords) ? p.routeCoords : [];
    if (coords.length < 2 || !hasValidPlayerPosition(p)) continue;
    let remaining = (Number(p.speedMps) || 20) * dtSec;
    // advance along polyline from current position
    // rebuild coords so first is current pos
    let curLon = p.lon, curLat = p.lat;
    // find closest segment progress by walking from front
    let i = 0;
    // consume segments
    let newCoords = [[curLon, curLat], ...coords.slice(1)];
    while (remaining > 0 && newCoords.length >= 2) {
      const a = newCoords[0];
      const b = newCoords[1];
      const seg = haversineMeters(a[1], a[0], b[1], b[0]);
      if (seg <= 0.0001) { newCoords.splice(1, 1); continue; }
      if (remaining >= seg) {
        remaining -= seg;
        curLon = b[0]; curLat = b[1];
        newCoords.splice(0, 1); // advance past a
        // newCoords[0] is now b; keep going
        continue;
      } else {
        const t = remaining / seg;
        curLon = a[0] + (b[0] - a[0]) * t;
        curLat = a[1] + (b[1] - a[1]) * t;
        newCoords[0] = [curLon, curLat];
        remaining = 0;
      }
    }
    p.lon = curLon; p.lat = curLat;
    p.updatedAt = Date.now();
    if (newCoords.length < 2) {
      // arrived at route end (routable point; target may be an unroutable clicked point)
      const arrivedTarget = p.target ? { ...p.target } : null;
      p.routeCoords = [];
      // Keep unreachable clicked target for dashed-tail display (do not snap player position to it).
      if (arrivedTarget && hasValidGeoPosition(arrivedTarget.lat, arrivedTarget.lon)
        && hasValidGeoPosition(p.lat, p.lon)
        && haversineMeters(p.lat, p.lon, Number(arrivedTarget.lat), Number(arrivedTarget.lon)) > 15) {
        p.target = { lat: Number(arrivedTarget.lat), lon: Number(arrivedTarget.lon) };
      } else {
        p.target = null;
      }
      wsBroadcast({ type: 'player_arrived', playerId: p.id, lat: p.lat, lon: p.lon, target: p.target });
    } else {
      p.routeCoords = newCoords;
    }
    changed = true;
  }

  // drones
  for (const d of serverGameState.drones.values()) {
    const coords = Array.isArray(d.routeCoords) ? d.routeCoords : [];
    if (!d.moving || coords.length < 2 || !Number.isFinite(d.lat) || !Number.isFinite(d.lon)) continue;
    let remaining = (Number(d.speedMps) || 15) * dtSec;
    let curLon = d.lon, curLat = d.lat;
    let newCoords = [[curLon, curLat], ...coords.slice(1)];
    while (remaining > 0 && newCoords.length >= 2) {
      const a = newCoords[0];
      const b = newCoords[1];
      const seg = haversineMeters(a[1], a[0], b[1], b[0]);
      if (seg <= 0.0001) { newCoords.splice(1, 1); continue; }
      if (remaining >= seg) {
        remaining -= seg;
        curLon = b[0]; curLat = b[1];
        newCoords.splice(0, 1);
        continue;
      } else {
        const t = remaining / seg;
        curLon = a[0] + (b[0] - a[0]) * t;
        curLat = a[1] + (b[1] - a[1]) * t;
        newCoords[0] = [curLon, curLat];
        remaining = 0;
      }
    }
    d.lon = curLon; d.lat = curLat;
    d.updatedAt = Date.now();
    if (newCoords.length < 2) {
      const arrivedTarget = d.target ? { ...d.target } : null;
      d.routeCoords = [];
      d.target = null;
      d.moving = false;
      console.log('[smdr-drone] arrived', { droneId: d.id, lat: d.lat, lon: d.lon, target: arrivedTarget, reason: 'route_exhausted' });
      wsBroadcast({ type: 'drone_arrived', droneId: d.id, lat: d.lat, lon: d.lon, ownerPlayerId: d.ownerPlayerId });
    } else {
      d.routeCoords = newCoords;
    }
    changed = true;
  }

  if (changed) wsBroadcastState();
}

setInterval(() => {
  try { tickMovement(0.1); } catch (e) { console.error('[smdr] tick error', e); }
}, 100);

function setupWebSocketServer(httpServer) {
  httpServer.on('upgrade', (req, socket) => {
    try {
      const url = new URL(req.url || '/', `http://${req.headers.host || 'localhost'}`);
      if (url.pathname !== '/ws') { socket.destroy(); return; }
      const key = String(req.headers['sec-websocket-key'] || '');
      if (!key) { socket.destroy(); return; }
      const accept = crypto.createHash('sha1').update(key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest('base64');
      socket.write([
        'HTTP/1.1 101 Switching Protocols',
        'Upgrade: websocket',
        'Connection: Upgrade',
        `Sec-WebSocket-Accept: ${accept}`,
        '', ''
      ].join('\r\n'));

      const ws = { socket, playerId: null };
      const client = { ws, playerId: null };
      wsClients.add(client);

      // assign player (unique sequential id: Player 1, Player 2, ...)
      const num = nextPlayerNum++;
      const playerId = `player-${num}`;
      const assigned = {
        id: playerId,
        playerNum: num,
        name: `Player ${num}`,
        lat: null, lon: null, heading: null,
        routeCoords: [],
        target: null,
        speedMps: 20,
        updatedAt: Date.now(),
      };
      serverGameState.players.set(playerId, assigned);
      client.playerId = playerId;
      ws.playerId = playerId;
      let helloSent = false;
      const sendInitialHello = () => {
        if (helloSent) return;
        helloSent = true;
        const p = serverGameState.players.get(client.playerId) || assigned;
        const hasSavedPos = hasValidPlayerPosition(p);
        wsSend(ws, { type: 'hello', playerId: p.id, playerNum: p.playerNum, name: p.name, lat: hasSavedPos ? p.lat : null, lon: hasSavedPos ? p.lon : null });
        wsBroadcastState();
      };
      // Give client a moment to send player.resume before sending default hello.
      const helloTimer = setTimeout(sendInitialHello, 700);

      let buf = Buffer.alloc(0);
      socket.on('data', async (chunk) => {
        buf = Buffer.concat([buf, chunk]);
        buf = parseWsFrames(buf, async (msg) => {
          if (msg.type === 'close') { try { socket.end(); } catch {} return; }
          if (msg.type === 'ping') {
            // pong
            try {
              const p = msg.payload || Buffer.alloc(0);
              let header;
              if (p.length < 126) header = Buffer.from([0x8A, p.length]);
              else if (p.length < 65536) { header = Buffer.alloc(4); header[0]=0x8A; header[1]=126; header.writeUInt16BE(p.length,2); }
              else { header = Buffer.alloc(10); header[0]=0x8A; header[1]=127; header.writeBigUInt64BE(BigInt(p.length),2); }
              socket.write(Buffer.concat([header, p]));
            } catch {}
            return;
          }
          if (msg.type !== 'text') return;
          const data = msg.data || {};
          try {
            if (data.type === 'player.resume') {
              const requestedId = String(data.playerId || '').trim().slice(0, 80);
              if (requestedId) {
                const existing = serverGameState.players.get(requestedId);
                if (existing) {
                  if (client.playerId && client.playerId !== requestedId) {
                    const temp = serverGameState.players.get(client.playerId);
                    const otherUsingTemp = Array.from(wsClients).some(c => c !== client && c.playerId === client.playerId);
                    if (!otherUsingTemp && temp && !Number.isFinite(temp.lat) && !Number.isFinite(temp.lon)) {
                      serverGameState.players.delete(client.playerId);
                    }
                  }
                  client.playerId = requestedId;
                  ws.playerId = requestedId;
                  existing.updatedAt = Date.now();
                  if (data.name) existing.name = String(data.name).slice(0, 40);
                  helloSent = true;
                  try { clearTimeout(helloTimer); } catch {}
                  const hasSavedPos = hasValidPlayerPosition(existing);
                  wsSend(ws, { type: 'hello', playerId: existing.id, playerNum: existing.playerNum, name: existing.name, lat: hasSavedPos ? existing.lat : null, lon: hasSavedPos ? existing.lon : null });
                  savePlayersState();
                  wsBroadcastState();
                  return;
                }
              }
              // unknown id: fall through to normal hello/current assignment
              helloSent = true;
              try { clearTimeout(helloTimer); } catch {}
              const cur = ensurePlayer(client.playerId);
              const hasSavedPos = hasValidPlayerPosition(cur);
              wsSend(ws, {
                type: 'hello',
                playerId: cur.id,
                playerNum: cur.playerNum,
                name: cur.name,
                lat: hasSavedPos ? cur.lat : null,
                lon: hasSavedPos ? cur.lon : null,
              });
              return;
            } else if (data.type === 'player.spawn') {
              const p = ensurePlayer(client.playerId);
              if (hasValidGeoPosition(data.lat, data.lon)) {
                const nlat = Number(data.lat); const nlon = Number(data.lon);
                const hasPos = hasValidPlayerPosition(p);
                const dist = hasPos ? haversineMeters(p.lat, p.lon, nlat, nlon) : 0;
                // Prevent accidental teleports/jumps once spawned; allow initial placement only.
                // Explicit start-screen spawn can reset stale saved position.
                const allowReset = data.reset === true;
                if (!hasPos || dist <= 300 || allowReset) {
                  p.lat = nlat; p.lon = nlon;
                  p.target = null;
                  p.routeCoords = [];
                }
              }
              if (data.name) p.name = String(data.name).slice(0, 40);
              p.updatedAt = Date.now();
              savePlayersState();
              wsBroadcastState();
            } else if (data.type === 'player.move') {
              const p = ensurePlayer(client.playerId);
              // allow client to report current position as starting point (server-authoritative for path/progress)
              if (hasValidGeoPosition(data.fromLat, data.fromLon)) {
                const fromLat = Number(data.fromLat);
                const fromLon = Number(data.fromLon);
                if (!hasValidPlayerPosition(p) || haversineMeters(p.lat, p.lon, fromLat, fromLon) < 500) {
                  p.lat = fromLat; p.lon = fromLon;
                }
              }
              if (!hasValidGeoPosition(data.lat, data.lon)) throw new Error('Invalid destination');
              await startPlayerMove(client.playerId, Number(data.lat), Number(data.lon));
            } else if (data.type === 'player.stop') {
              const p = ensurePlayer(client.playerId);
              p.routeCoords = []; p.target = null; p.updatedAt = Date.now();
              wsBroadcast({ type: 'player_route', playerId: p.id, routeCoords: [], target: null });
              wsBroadcastState();
            } else if (data.type === 'player.position') {
              // lightweight position sync (e.g. initial placement / teleport) - only when not moving
              const p = ensurePlayer(client.playerId);
              if ((!p.routeCoords || p.routeCoords.length < 2) && hasValidGeoPosition(data.lat, data.lon)) {
                const nlat = Number(data.lat); const nlon = Number(data.lon);
                const hasPos = hasValidPlayerPosition(p);
                const dist = hasPos ? haversineMeters(p.lat, p.lon, nlat, nlon) : 0;
                // Once spawned, do not allow jumps to a far-away position.
                // Never accept invalid/null/(0,0) coordinates.
                if (!hasPos || dist <= 300) {
                  p.lat = nlat; p.lon = nlon;
                  p.updatedAt = Date.now();
                  savePlayersState();
                  wsBroadcastState();
                }
              }
            } else if (data.type === 'drone.register') {
              const id = String(data.droneId || '').trim().slice(0, 120);
              if (!id) return;
              const lat = Number(data.lat); const lon = Number(data.lon);
              if (Number.isFinite(lat) && Number.isFinite(lon)) {
                const nfz = pointInNoFlyZone(lat, lon);
                if (nfz) { wsSend(ws, { type:'error', message:`Cannot spawn drone in no-fly zone${nfz.name ? ` (${nfz.name})` : ''}.` }); return; }
              }
              const d = ensureDrone(id, client.playerId, ensurePlayer(client.playerId).name);
              // Don't overwrite server-authoritative in-flight position with periodic client snapshots.
              if (d.moving) {
                console.log('[smdr-drone] register ignored position (moving)', { droneId: id, by: client.playerId });
              } else if (Number.isFinite(lat) && Number.isFinite(lon)) {
                d.lat = lat; d.lon = lon;
              }
              if (data.kind) d.kind = String(data.kind).slice(0,40);
              if (data.name) d.name = String(data.name).slice(0,60);
              d.ownerPlayerId = client.playerId;
              d.ownerName = ensurePlayer(client.playerId).name;
              d.updatedAt = Date.now();
              wsBroadcastState();
            } else if (data.type === 'drone.move') {
              const id = String(data.droneId || '').trim().slice(0, 120);
              if (!id) return;
              const p = ensurePlayer(client.playerId);
              await startDroneMove(id, Number(data.lat), Number(data.lon), Number(data.speedMps) || 15, {
                ownerPlayerId: client.playerId,
                ownerName: p.name,
                lat: Number.isFinite(Number(data.fromLat)) ? Number(data.fromLat) : undefined,
                lon: Number.isFinite(Number(data.fromLon)) ? Number(data.fromLon) : undefined,
                kind: data.kind,
                name: data.name,
              });
            } else if (data.type === 'drone.stop') {
              const id = String(data.droneId || '').trim().slice(0, 120);
              if (!id) return;
              console.log('[smdr-drone] stop requested', { droneId: id, by: client.playerId });
              stopDroneMove(id);
            } else if (data.type === 'drone.remove') {
              const id = String(data.droneId || '').trim().slice(0, 120);
              if (!id) return;
              serverGameState.drones.delete(id);
              wsBroadcast({ type:'drone_removed', droneId:id });
              wsBroadcastState();
            } else if (data.type === 'drone.position') {
              const id = String(data.droneId || '').trim().slice(0, 120);
              if (!id) return;
              const d = ensureDrone(id, client.playerId, ensurePlayer(client.playerId).name);
              if (!d.moving && Number.isFinite(Number(data.lat)) && Number.isFinite(Number(data.lon))) {
                const nlat = Number(data.lat); const nlon = Number(data.lon);
                const nfz = pointInNoFlyZone(nlat, nlon);
                if (nfz) { wsSend(ws, { type:'error', message:`Drone cannot enter no-fly zone${nfz.name ? ` (${nfz.name})` : ''}.` }); return; }
                d.lat = nlat; d.lon = nlon; d.updatedAt = Date.now();
                wsBroadcastState();
              }
            } else if (data.type === 'ping') {
              wsSend(ws, { type:'pong', t: Date.now() });
            }
          } catch (e) {
            wsSend(ws, { type: 'error', message: e?.message || String(e) });
          }
        });
      });
      socket.on('close', () => { wsClients.delete(client); savePlayersState(); wsBroadcastState(); });
      socket.on('error', () => { wsClients.delete(client); savePlayersState(); });
    } catch (e) {
      try { socket.destroy(); } catch {}
    }
  });
}

const { server, protocol } = await createWebServer({
  keyPath: config.sslKeyPath,
  certPath: config.sslCertPath,
  name: 'super-mega-drone-rpg',
  handler: async (req, res) => {
    const url = new URL(req.url, `http://${req.headers.host || 'localhost'}`);
    // Serve RPG Maker UI from the same container: /maker
    if (req.method === 'GET' && (url.pathname === '/maker' || url.pathname === '/maker/')) {
      return serveStatic({ url: '/index.html', headers: req.headers }, res, makerPublicDir);
    }
    if (url.pathname.startsWith('/maker/')) {
      return serveStatic({ url: url.pathname.slice('/maker'.length) || '/', headers: req.headers }, res, makerPublicDir);
    }

    if (req.method === 'GET' && url.pathname === '/api/osrm-local/status') {
      const status = await getLocalOsrmStatus();
      return sendJson(res, 200, status);
    }

    if (req.method === 'GET' && url.pathname.startsWith('/api/osrm-local/')) {
      try {
        let upstreamPath = url.pathname.slice('/api/osrm-local'.length) || '/';
        // Public upstream uses /routed-foot/route/v1/driving/...; local osrm-routed expects /route/v1/driving/...
        upstreamPath = upstreamPath.replace(/^\/routed-foot\//, '/');
        const upstreamUrl = `${config.osrmLocalUrl}${upstreamPath}${url.search || ''}`;
        const controller = new AbortController();
        const timer = setTimeout(() => { try { controller.abort(); } catch {} }, 10000);
        let upstream;
        try {
          upstream = await fetch(upstreamUrl, {
            method: 'GET',
            headers: { 'accept': 'application/json, text/plain, */*' },
            signal: controller.signal,
          });
        } finally {
          clearTimeout(timer);
        }
        const body = Buffer.from(await upstream.arrayBuffer());
        res.writeHead(upstream.status, {
          'content-type': upstream.headers.get('content-type') || 'application/json; charset=utf-8',
          'cache-control': 'no-store',
          'access-control-allow-origin': '*',
        });
        res.end(body);
      } catch (e) {
        return sendJson(res, 502, { error: `Local OSRM proxy failed: ${e?.message || e}` });
      }
      return;
    }

    if (req.method === 'GET' && url.pathname.startsWith('/api/osrm/')) {
      try {
        const upstreamPath = url.pathname.slice('/api/osrm'.length) || '/';
        const upstreamUrl = `${config.osrmUpstream}${upstreamPath}${url.search || ''}`;
        const controller = new AbortController();
        const timer = setTimeout(() => { try { controller.abort(); } catch {} }, 10000);
        let upstream;
        try {
          upstream = await fetch(upstreamUrl, {
            method: 'GET',
            headers: { 'accept': 'application/json, text/plain, */*' },
            signal: controller.signal,
          });
        } finally {
          clearTimeout(timer);
        }
        const body = Buffer.from(await upstream.arrayBuffer());
        res.writeHead(upstream.status, {
          'content-type': upstream.headers.get('content-type') || 'application/json; charset=utf-8',
          'cache-control': 'no-store',
          'access-control-allow-origin': '*',
        });
        res.end(body);
      } catch (e) {
        return sendJson(res, 502, { error: `OSRM proxy failed: ${e?.message || e}` });
      }
      return;
    }

    if (req.method === 'GET' && url.pathname.startsWith('/api/overpass/')) {
      const upstreamPath = url.pathname.slice('/api/overpass'.length) || '/';
      const upstreamUrl = `${config.overpassUpstream}${upstreamPath}${url.search || ''}`;
      const query = url.search.slice(1); // e.g. data=[out:json]...
      try {
        const controller = new AbortController();
        const timer = setTimeout(() => { try { controller.abort(); } catch {} }, 30000);
        let upstream;
        try {
          // Try POST with form body first (Overpass prefers this for complex queries)
          upstream = await fetch(upstreamUrl, {
            method: 'POST',
            headers: {
              'accept': 'application/json, text/plain, */*',
              'content-type': 'application/x-www-form-urlencoded',
              'user-agent': 'Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36',
            },
            body: query,
            signal: controller.signal,
          });
        } catch (postErr) {
          // Fall back to GET with query string
          upstream = await fetch(upstreamUrl, {
            method: 'GET',
            headers: {
              'accept': 'application/json, text/plain, */*',
              'user-agent': 'Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36',
            },
            signal: controller.signal,
          });
        } finally {
          clearTimeout(timer);
        }
        const body = Buffer.from(await upstream.arrayBuffer());
        res.writeHead(upstream.status, {
          'content-type': upstream.headers.get('content-type') || 'application/json; charset=utf-8',
          'cache-control': 'no-store',
          'access-control-allow-origin': '*',
        });
        res.end(body);
      } catch (e) {
        console.error(`Overpass proxy failed for ${upstreamUrl}:`, e?.message || e);
        return sendJson(res, 502, { error: `Overpass proxy failed: ${e?.message || e}` });
      }
      return;
    }

    if (req.method === 'GET' && url.pathname === '/api/config') {
      return sendJson(res, 200, { osrmUrl: config.osrmUrl });
    }
    if (req.method === 'GET' && url.pathname === '/api/terrain-generator/status') {
      const status = await getTerrainGeneratorStatus();
      return sendJson(res, 200, status);
    }
    if (req.method === 'GET' && url.pathname === '/api/chat/events') {
      res.writeHead(200, {
        'content-type': 'text/event-stream; charset=utf-8',
        'cache-control': 'no-cache, no-transform',
        'connection': 'keep-alive',
        'x-accel-buffering': 'no',
      });
      res.write(`: connected\n\n`);
      // Send recent history so newly opened clients see context.
      for (const msg of chatHistory.slice(-50)) {
        try { res.write(`data: ${JSON.stringify(msg)}\n\n`); } catch {}
      }
      chatClients.add(res);
      req.on('close', () => { chatClients.delete(res); try { res.end(); } catch {} });
      return;
    }
    if (req.method === 'POST' && url.pathname === '/api/chat/send') {
      try {
        // Chat is only available when no drone/PX4 shell connection is active.
        if (activeDrone) {
          return sendJson(res, 409, { error: 'Chat disabled while drone/PX4 session is active' });
        }
        const payload = await readJsonBody(req);
        const text = String(payload.text || '').trim().slice(0, 500);
        if (!text) return sendJson(res, 400, { error: 'text required' });
        const name = String(payload.name || 'Player').trim().slice(0, 32) || 'Player';
        const msg = { id: chatNextId++, at: new Date().toISOString(), name, text };
        broadcastChat(msg);
        return sendJson(res, 200, { ok: true, msg });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/world-footprints') {
      try {
        const worlds = scanWorldFootprints();
        return sendJson(res, 200, { worlds });
      } catch (error) {
        return sendJson(res, 500, { error: error.message, worlds: [] });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/player-trail') {
      return sendJson(res, 200, loadPlayerTrail());
    }
    if (req.method === 'POST' && url.pathname === '/api/player-trail') {
      try {
        const payload = await readJsonBody(req);
        const incoming = Array.isArray(payload.points) ? payload.points : [];
        const current = loadPlayerTrail().points;
        const merged = mergeTrailPoints(current, incoming, 2);
        savePlayerTrail(merged);
        return sendJson(res, 200, { ok: true, count: merged.length });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/player-trail/clear') {
      try {
        await new Promise((resolve, reject) => {
          const child = spawn(process.execPath, [path.join(here, 'clear-player-tracks.mjs')], {
            env: { ...process.env, MAP_OBJECTS_DIR: config.mapObjectsDir },
            stdio: ['ignore', 'pipe', 'pipe'],
          });
          let stderr = '';
          child.stderr.on('data', (d) => { stderr += String(d); });
          child.on('error', reject);
          child.on('exit', (code) => code === 0 ? resolve() : reject(new Error(stderr || `clear-player-tracks exited with code ${code}`)));
        });
        return sendJson(res, 200, { ok: true });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }

    if (req.method === 'GET' && url.pathname === '/api/revealed-map') {
      const entityId = String(url.searchParams.get('entity') || 'player');
      const data = loadRevealedMap(entityId);
      return sendJson(res, 200, data);
    }
    if (req.method === 'GET' && url.pathname === '/api/game-state') {
      return sendJson(res, 200, gameStateSnapshot());
    }
    if (req.method === 'POST' && url.pathname === '/api/game-state/drone') {
      try {
        const payload = await readJsonBody(req);
        const id = String(payload.id || '').trim().slice(0, 120);
        const lat = Number(payload.lat);
        const lon = Number(payload.lon);
        if (!id || !Number.isFinite(lat) || !Number.isFinite(lon)) return sendJson(res, 400, { error: 'id, lat, lon required' });
        const prev = serverGameState.drones.get(id) || {};
        const next = {
          ...prev,
          id,
          kind: String(payload.kind || prev.kind || 'drone').slice(0, 40),
          name: String(payload.name || prev.name || payload.id || 'Drone').slice(0, 60),
          heading: Number.isFinite(Number(payload.heading)) ? Number(payload.heading) : (Number.isFinite(Number(prev.heading)) ? Number(prev.heading) : null),
          ownerPlayerId: String(payload.ownerPlayerId || prev.ownerPlayerId || '').slice(0, 80) || null,
          ownerName: String(payload.ownerName || prev.ownerName || '').slice(0, 60) || null,
          updatedAt: Date.now(),
        };
        // Don't overwrite server-authoritative in-flight position/route.
        if (!prev.moving) {
          next.lat = lat;
          next.lon = lon;
        } else {
          next.lat = Number.isFinite(Number(prev.lat)) ? Number(prev.lat) : lat;
          next.lon = Number.isFinite(Number(prev.lon)) ? Number(prev.lon) : lon;
          console.log('[smdr-drone] http state ignored position (moving)', { droneId: id });
        }
        serverGameState.drones.set(id, next);
        return sendJson(res, 200, { ok: true });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'POST' && url.pathname === '/api/game-state/drone/remove') {
      try {
        const payload = await readJsonBody(req);
        const id = String(payload.id || '').trim();
        if (id) serverGameState.drones.delete(id);
        return sendJson(res, 200, { ok: true });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'GET' && url.pathname === '/api/map-objects/npcs') {
      return sendJson(res, 200, { version: 1, npcs: serverGameState.npcs });
    }
    if (req.method === 'POST' && url.pathname === '/api/map-objects/npcs') {
      try {
        const payload = await readJsonBody(req);
        const npc = normalizeNpc(payload);
        if (!npc) return sendJson(res, 400, { error: 'Invalid NPC (lat/lon required)' });
        serverGameState.npcs.push(npc);
        persistNpcs();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, npc, npcs: serverGameState.npcs });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'PUT' && url.pathname.startsWith('/api/map-objects/npcs/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const payload = await readJsonBody(req);
        const idx = serverGameState.npcs.findIndex(n => n.id === id);
        if (idx < 0) return sendJson(res, 404, { error: 'NPC not found' });
        const npc = normalizeNpc({ ...serverGameState.npcs[idx], ...payload, id });
        if (!npc) return sendJson(res, 400, { error: 'Invalid NPC' });
        serverGameState.npcs[idx] = npc;
        persistNpcs();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, npc, npcs: serverGameState.npcs });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'DELETE' && url.pathname.startsWith('/api/map-objects/npcs/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const before = serverGameState.npcs.length;
        serverGameState.npcs = serverGameState.npcs.filter(n => n.id !== id);
        if (serverGameState.npcs.length === before) {
          // Backward compat: object IDs may still be deleted via old endpoint.
          const beforeObj = (serverGameState.objects || []).length;
          serverGameState.objects = (serverGameState.objects || []).filter(o => o.id !== id);
          if (serverGameState.objects.length === beforeObj) return sendJson(res, 404, { error: 'NPC not found' });
          persistObjects();
          wsBroadcastState();
          return sendJson(res, 200, { ok: true, objects: serverGameState.objects });
        }
        persistNpcs();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, npcs: serverGameState.npcs });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }

    if (req.method === 'GET' && url.pathname === '/api/map-objects/objects') {
      return sendJson(res, 200, { version: 1, objects: serverGameState.objects || [] });
    }
    if (req.method === 'POST' && url.pathname === '/api/map-objects/objects') {
      try {
        const payload = await readJsonBody(req);
        const obj = normalizeObject(payload);
        if (!obj) return sendJson(res, 400, { error: 'Invalid object (lat/lon/mode required)' });
        serverGameState.objects = Array.isArray(serverGameState.objects) ? serverGameState.objects : [];
        serverGameState.objects.push(obj);
        persistObjects();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, object: obj, objects: serverGameState.objects });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'PUT' && url.pathname.startsWith('/api/map-objects/objects/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const payload = await readJsonBody(req);
        serverGameState.objects = Array.isArray(serverGameState.objects) ? serverGameState.objects : [];
        const idx = serverGameState.objects.findIndex(o => o.id === id);
        if (idx < 0) return sendJson(res, 404, { error: 'Object not found' });
        const obj = normalizeObject({ ...serverGameState.objects[idx], ...payload, id });
        if (!obj) return sendJson(res, 400, { error: 'Invalid object' });
        serverGameState.objects[idx] = obj;
        persistObjects();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, object: obj, objects: serverGameState.objects });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'DELETE' && url.pathname.startsWith('/api/map-objects/objects/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        serverGameState.objects = Array.isArray(serverGameState.objects) ? serverGameState.objects : [];
        const before = serverGameState.objects.length;
        serverGameState.objects = serverGameState.objects.filter(o => o.id !== id);
        if (serverGameState.objects.length === before) return sendJson(res, 404, { error: 'Object not found' });
        persistObjects();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, objects: serverGameState.objects });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'POST' && url.pathname === '/api/revealed-map') {
      try {
        const payload = await readJsonBody(req);
        const entityId = String(payload.entity || 'player');
        const incoming = Array.isArray(payload.points) ? payload.points : [];
        const current = loadRevealedMap(entityId).points;
        const merged = mergeRevealedPoints(current, incoming, 10);
        saveRevealedMap(merged, entityId);
        return sendJson(res, 200, { ok: true, entityId: safeEntityId(entityId), count: merged.length });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/revealed-map/clear') {
      try {
        const payload = await readJsonBody(req).catch(() => ({}));
        const entityId = String(payload.entity || url.searchParams.get('entity') || 'player');
        saveRevealedMap([], entityId);
        return sendJson(res, 200, { ok: true, entityId: safeEntityId(entityId), count: 0 });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/map-objects/no-fly-zones') {
      return sendJson(res, 200, { version: 1, zones: serverGameState.noFlyZones || [] });
    }
    if (req.method === 'POST' && url.pathname === '/api/map-objects/no-fly-zones') {
      try {
        const payload = await readJsonBody(req);
        const zone = normalizeNoFlyZone(payload);
        if (!zone) return sendJson(res, 400, { error: 'Invalid no-fly zone (west,south,east,north required)' });
        serverGameState.noFlyZones = Array.isArray(serverGameState.noFlyZones) ? serverGameState.noFlyZones : [];
        serverGameState.noFlyZones.push(zone);
        persistNoFlyZones();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, zone, zones: serverGameState.noFlyZones });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'DELETE' && url.pathname.startsWith('/api/map-objects/no-fly-zones/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const before = (serverGameState.noFlyZones || []).length;
        serverGameState.noFlyZones = (serverGameState.noFlyZones || []).filter(z => z.id !== id);
        if (serverGameState.noFlyZones.length === before) return sendJson(res, 404, { error: 'No-fly zone not found' });
        persistNoFlyZones();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, zones: serverGameState.noFlyZones });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }

    if (req.method === 'GET' && url.pathname === '/api/map-objects/mine-zones') {
      return sendJson(res, 200, { version: 1, zones: serverGameState.mineZones || [] });
    }
    if (req.method === 'POST' && url.pathname === '/api/map-objects/mine-zones') {
      try {
        const payload = await readJsonBody(req);
        const zone = normalizeMineZone(payload);
        if (!zone) return sendJson(res, 400, { error: 'Invalid mine zone (west,south,east,north required)' });
        serverGameState.mineZones = Array.isArray(serverGameState.mineZones) ? serverGameState.mineZones : [];
        serverGameState.mineZones.push(zone);
        persistMineZones();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, zone, zones: serverGameState.mineZones });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'DELETE' && url.pathname.startsWith('/api/map-objects/mine-zones/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const before = (serverGameState.mineZones || []).length;
        serverGameState.mineZones = (serverGameState.mineZones || []).filter(z => z.id !== id);
        if (serverGameState.mineZones.length === before) return sendJson(res, 404, { error: 'Mine zone not found' });
        persistMineZones();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, zones: serverGameState.mineZones });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/map-objects/objective-zones') {
      return sendJson(res, 200, { version: 1, zones: serverGameState.objectiveZones || [] });
    }
    if (req.method === 'POST' && url.pathname === '/api/map-objects/objective-zones') {
      try {
        const payload = await readJsonBody(req);
        const zone = normalizeObjectiveZone(payload);
        if (!zone) return sendJson(res, 400, { error: 'Invalid objective zone (west,south,east,north required)' });
        serverGameState.objectiveZones = Array.isArray(serverGameState.objectiveZones) ? serverGameState.objectiveZones : [];
        serverGameState.objectiveZones.push(zone);
        persistObjectiveZones();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, zone, zones: serverGameState.objectiveZones });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'DELETE' && url.pathname.startsWith('/api/map-objects/objective-zones/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const before = (serverGameState.objectiveZones || []).length;
        serverGameState.objectiveZones = (serverGameState.objectiveZones || []).filter(z => z.id !== id);
        if (serverGameState.objectiveZones.length === before) return sendJson(res, 404, { error: 'Objective zone not found' });
        persistObjectiveZones();
        wsBroadcastState();
        return sendJson(res, 200, { ok: true, zones: serverGameState.objectiveZones });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }

    if (req.method === 'POST' && url.pathname === '/api/save-map') {
      try {
        const payload = await readJsonBody(req).catch(() => ({}));
        const rawName = String(payload.name || '').trim();
        const name = rawName.slice(0, 60) || `map-${new Date().toISOString().replace(/[:.]/g,'-')}`;
        const safeName = name.replace(/[^A-Za-z0-9._-]+/g, '_').slice(0, 80) || `map_${Date.now()}`;
        const dir = path.join(config.mapObjectsDir, 'saved_maps');
        mkdirSync(dir, { recursive: true });
        const file = path.join(dir, `${safeName}.json`);
        const data = {
          version: 1,
          name,
          savedAt: new Date().toISOString(),
          npcs: Array.isArray(serverGameState.npcs) ? serverGameState.npcs : [],
          objects: Array.isArray(serverGameState.objects) ? serverGameState.objects : [],
          noFlyZones: Array.isArray(serverGameState.noFlyZones) ? serverGameState.noFlyZones : [],
          mineZones: Array.isArray(serverGameState.mineZones) ? serverGameState.mineZones : [],
          objectiveZones: Array.isArray(serverGameState.objectiveZones) ? serverGameState.objectiveZones : [],
        };
        const tmp = file + '.tmp';
        writeFileSync(tmp, JSON.stringify(data, null, 2));
        renameSync(tmp, file);
        return sendJson(res, 200, { ok: true, name, file: `${safeName}.json` });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/reset-map') {
      try {
        const scriptPath = path.join(here, 'reset-map.mjs');
        const result = await new Promise((resolve, reject) => {
          const child = spawn(process.execPath, [scriptPath], {
            env: { ...process.env, REVEALED_MAP_DIR: config.revealedMapDir, MAP_OBJECTS_DIR: config.mapObjectsDir },
            stdio: ['ignore', 'pipe', 'pipe'],
          });
          let stdout = ''; let stderr = '';
          child.stdout.on('data', (d) => { stdout += String(d); });
          child.stderr.on('data', (d) => { stderr += String(d); });
          child.on('error', reject);
          child.on('exit', (code) => code === 0 ? resolve({ stdout, stderr }) : reject(new Error(stderr || `reset-map exited with code ${code}`)));
        });
        serverGameState.npcs = [];
        serverGameState.objects = [];
        serverGameState.noFlyZones = [];
        serverGameState.mineZones = [];
        serverGameState.objectiveZones = [];
        persistNpcs();
        persistObjects();
        wsBroadcast({ type: 'map_reset', ts: Date.now() });
        wsBroadcastState();
        let details = {};
        try { details = JSON.parse((result.stdout || '{}').trim() || '{}'); } catch {}
        return sendJson(res, 200, { ok: true, ...details });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/control/status') {
      return sendJson(res, 200, getControlStatus());
    }
    if (req.method === 'POST' && url.pathname === '/api/stop-simulation') {
      try {
        const stopped = await stopSimulation();
        return sendJson(res, 200, { ok: true, stopped });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/control/px4-command') {
      try {
        const payload = await readJsonBody(req);
        const command = String(payload.command || '').trim();
        const droneId = payload.droneId ? String(payload.droneId) : null;
        if (!command) return sendJson(res, 400, { error: 'command required' });
        const result = await sendPx4ShellCommand(command, { droneId });
        return sendJson(res, 200, result);
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/cameras') {
      return sendJson(res, 200, {
        ok: true,
        activeDroneId: activeDrone?.droneId || null,
        cameras: getCameraRegistrySnapshot(),
      });
    }
    if (req.method === 'GET' && url.pathname === '/api/drones') {
      const cameras = getCameraRegistrySnapshot();
      return sendJson(res, 200, {
        ok: true,
        activeDroneId: activeDrone?.droneId || null,
        drones: Array.from(activeDrones.values()).map(d => {
          const cam = cameras.find(c => c.droneId === d.droneId || c.instance === d.instance || c.systemId === (Number(d.instance) + 1));
          return {
            droneId: d.droneId,
            instance: d.instance,
            model: d.model,
            worldName: d.worldName,
            worldPath: d.worldPath,
            systemId: Number(d.instance) + 1,
            lat: activeDronePose && activeDrone?.droneId === d.droneId ? activeDronePose.lat : null,
            lon: activeDronePose && activeDrone?.droneId === d.droneId ? activeDronePose.lon : null,
            camera: cam || null,
            videoPath: `/api/video-stream?instance=${d.instance}`,
          };
        }),
      });
    }
    if (req.method === 'POST' && url.pathname === '/api/control/select') {
      try {
        const payload = await readJsonBody(req);
        const droneId = String(payload.droneId || '');
        const d = activeDrones.get(droneId);
        if (!d) return sendJson(res, 404, { error: 'Drone not found' });
        activeDrone = d;
        startControlHeartbeat();
        try { startVideoBridge(activeDrone.instance); } catch {}
        return sendJson(res, 200, { ok: true, ...getControlStatus() });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }

    if (req.method === 'POST' && url.pathname === '/api/control/start') {
      try {
        if (!activeDrone) return sendJson(res, 400, { error: 'No active drone. Use Fly drone first.' });
        startControlHeartbeat();
        const video = startVideoBridge(activeDrone.instance);
        // Prevent PX4 from auto-disarming on ground before the user applies throttle.
        try { await sendPx4ShellCommand('param set COM_DISARM_PRFLT 0'); } catch {}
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
      const instanceParam = Number(url.searchParams.get('instance'));
      const instance = Number.isFinite(instanceParam) ? instanceParam : (activeDrone?.instance ?? null);
      if (instance === null) { res.writeHead(404); res.end('No active drone'); return; }
      const port = 18080 + instance;
      const http = (await import('node:http')).default;
      const proxyReq = http.request({ hostname: '127.0.0.1', port, path: '/stream', method: 'GET' }, (proxyRes) => {
        res.writeHead(proxyRes.statusCode || 200, {
          ...proxyRes.headers,
          'Cache-Control': 'no-store, no-cache, must-revalidate, proxy-revalidate',
          'Pragma': 'no-cache',
          'Expires': '0',
          'X-Accel-Buffering': 'no',
        });
        proxyRes.pipe(res);
      });
      proxyReq.on('error', (e) => { if (!res.headersSent) { res.writeHead(502); res.end(String(e.message)); } });
      req.on('close', () => { try { proxyReq.destroy(); } catch {} try { res.end(); } catch {} });
      proxyReq.end();
      return;
    }
    if (req.method === 'POST' && url.pathname === '/api/prepare-simulation') {
      try {
        const payload = await readJsonBody(req);
        const worldPath = String(payload.worldPath || '');
        if (!worldPath) return sendJson(res, 400, { error: 'worldPath required' });
        const worlds = scanWorldFootprints();
        const world = worlds.find((w) => w.path === worldPath);
        if (!world) return sendJson(res, 404, { error: `World not found: ${worldPath}` });
        console.log(`[smdr] Preparing simulation world: ${world.path}`);
        const gazeboResult = await ensureGazeboWorld(world);
        console.log(`[smdr] Gazebo world start: ${JSON.stringify(gazeboResult)}`);
        await waitForGazeboReady(world.name, 120000);
        return sendJson(res, 200, { ok: true, world: { name: world.name, path: world.path }, gazeboResult });
      } catch (error) {
        console.error('[smdr] prepare-simulation failed:', error.message);
        return sendJson(res, 500, { error: error.message });
      }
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
        const spawnHeightAboveGround = 15;
        const z = groundZ !== null ? groundZ + spawnHeightAboveGround : (Number.isFinite(Number(payload.z)) ? Number(payload.z) : 5);

        console.log(`[smdr] Fly drone requested: world=${world.path} gps=(${lat},${lon}) local=(${x.toFixed(2)},${y.toFixed(2)},${z.toFixed(2)}) groundZ=${groundZ}`);

        // 1) Start/select gazebo world container for this world
        const gazeboResult = await ensureGazeboWorld(world);
        console.log(`[smdr] Gazebo world start: ${JSON.stringify(gazeboResult)}`);

        // 2) Wait for Gazebo world to be ready
        await waitForGazeboReady(world.name, 120000);

        // 3) Spawn drone model in Gazebo, then start PX4 container to attach to it.
        const instance = nextDroneInstance++;
        const droneId = `${model}_${instance}`;
        // Clean any stale model with same name, then create it (drone-master pattern).
        await removeGazeboModel(world.name, droneId);
        await runGazeboSpawn(world.name, droneId, model, x, y, z, 0);
        // GstCameraSystem outputs on UDP 5600+instance; video_text_overlay reads VIDEO_INPUT_PORT and forwards to VIDEO_OUTPUT_PORT.
        // SMDR's MJPEG bridge listens on 15600+instance.
        const videoBridgeOutputPort = 15600 + instance; // where SMDR bridge listens
        let spawnResult;
        try {
          spawnResult = await startPx4Container(instance, model, x, y, z, droneId, 0, { videoOutputPort: videoBridgeOutputPort });
        } catch (err) {
          // Avoid leaving a spawned-but-uncontrolled model behind on PX4/container start failure.
          try { await removeGazeboModel(world.name, droneId); } catch {}
          throw err;
        }

        activeDrone = {
          droneId, instance, model, x, y, z,
          videoOutputPort: videoBridgeOutputPort,
          mavlinkCommandPort: 18600 + instance * 10,        // DM/SMDR MAVLink link (PX4 listens)
          mavlinkReceivePort: 14600 + instance * 10,        // DM/SMDR MAVLink link (PX4 streams to)
          mavlinkPrimaryCommandPort: 18571 + instance * 10, // PX4 primary (QGC) link listen port
          worldName: world.name,
          worldPath: world.path,
        };
        activeDrones.set(droneId, activeDrone);
        activeDronePose = { x, y, z, lat, lon, heading: 0, updatedAt: new Date().toISOString() };
        startActiveDroneTelemetry(activeDrone).catch((e) => console.warn('[smdr] telemetry start failed:', e.message));
        // Start GCS heartbeats immediately so PX4 preflight passes once the link is up.
        startControlHeartbeat();
        // Start video bridge early so feed is ready when frontend connects.
        try { startVideoBridge(activeDrone.instance); } catch (e) { console.warn('[smdr] video bridge start failed:', e.message); }

        return sendJson(res, 200, { ok: true, world: { name: world.name, path: world.path }, local: { x, y, z }, groundZ, gazeboResult, spawnResult, control: getControlStatus() });
      } catch (error) {
        console.error('[smdr] fly-drone failed:', error.message);
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'POST' && url.pathname === '/api/generate-world') {
      try {
        const payload = await readJsonBody(req);
        const bounds = payload.bounds || {};
        const west = Number(bounds.west), south = Number(bounds.south), east = Number(bounds.east), north = Number(bounds.north);
        if (![west,south,east,north].every(Number.isFinite)) return sendJson(res, 400, { error: 'Invalid bounds' });
        if (east <= west || north <= south) return sendJson(res, 400, { error: 'Invalid bounds (empty area)' });
        // Prevent absurdly large requests
        const latSpan = north - south;
        const lonSpan = east - west;
        if (latSpan > 0.2 || lonSpan > 0.2) return sendJson(res, 400, { error: 'Selected area is too large. Please draw a smaller box.' });
        const rawName = String(payload.name || 'rpg_world').trim().slice(0, 64);
        const mapName = rawName.replace(/[^A-Za-z0-9_-]+/g, '_').replace(/^_+|_+$/g, '') || `rpg_world_${Date.now()}`;
        const mapboxApiKey = String(payload.mapboxApiKey || '').trim();
        const id = `gw_${Date.now()}_${Math.random().toString(36).slice(2,8)}`;
        const job = { id, status: 'queued', message: 'Queued...', progress: 0, total: 0, error: null, worldName: mapName };
        generateWorldJobs.set(id, job);
        runGenerateWorldJob(id, { bounds: { west, south, east, north }, mapName, mapboxApiKey }).catch((e) => {
          job.status = 'failed'; job.error = e.message; job.message = e.message;
        });
        return sendJson(res, 200, { ok: true, jobId: id, status: job.status });
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }
    if (req.method === 'GET' && url.pathname === '/api/generate-world/status') {
      const id = String(url.searchParams.get('id') || '');
      const job = generateWorldJobs.get(id);
      if (!job) return sendJson(res, 404, { error: 'Job not found' });
      return sendJson(res, 200, { ok: true, job });
    }

    // --- Escort mode endpoints ---
    if (req.method === 'GET' && url.pathname === '/api/escort/config') {
      const state = loadEscortSession();
      const role = config.escortMode || 'spectator';
      const base = escortRoleView(state, role);
      return sendJson(res, 200, {
        ...base,
        role,
        active: !!config.escortMode,
        ports: { escorter: config.escortEscorterPort, attacker: config.escortAttackerPort },
      });
    }

    if (req.method === 'GET' && url.pathname === '/api/escort/state') {
      const state = loadEscortSession();
      const role = config.escortMode || 'spectator';
      return sendJson(res, 200, escortRoleView(state, role));
    }

    if (req.method === 'POST' && url.pathname === '/api/escort/state') {
      try {
        const payload = await readJsonBody(req);
        const state = loadEscortSession();
        const role = config.escortMode || String(payload.role || '');
        const now = new Date().toISOString();
        if (role === 'escorter') {
          const lat = Number(payload.lat); const lon = Number(payload.lon);
          if (Number.isFinite(lat) && Number.isFinite(lon)) {
            state.escorter = { lat, lon, updatedAt: now };
            // win condition: escorter reached goal
            if (state.status === 'active') {
              const dGoal = haversineMeters(lat, lon, state.goal.lat, state.goal.lon);
              if (dGoal <= ESCORT_GOAL_M) {
                state.status = 'escorter_won';
                state.winner = 'escorter';
              }
            }
          }
        } else if (role === 'attacker') {
          const lat = Number(payload.lat); const lon = Number(payload.lon);
          if (Number.isFinite(lat) && Number.isFinite(lon)) {
            state.attacker = { lat, lon, updatedAt: now };
          }
          if (Array.isArray(payload.attackerDrones)) {
            // replace attacker drones list with reported positions (trusted from attacker instance)
            state.attackerDrones = payload.attackerDrones.map((d) => ({
              id: String(d.id || ''),
              lat: Number(d.lat),
              lon: Number(d.lon),
              heading: Number(d.heading) || 0,
            })).filter((d) => d.id && Number.isFinite(d.lat) && Number.isFinite(d.lon)).slice(0, 8);
          }
          // win condition: any attacker drone hits escorter
          if (state.status === 'active' && state.escorter && Number.isFinite(state.escorter.lat)) {
            for (const dr of (state.attackerDrones || [])) {
              const d = haversineMeters(dr.lat, dr.lon, state.escorter.lat, state.escorter.lon);
              if (d <= ESCORT_DRONE_HIT_M) {
                state.status = 'attacker_won';
                state.winner = 'attacker';
                break;
              }
            }
          }
        }
        saveEscortSession(state);
        return sendJson(res, 200, escortRoleView(state, config.escortMode || role));
      } catch (error) {
        return sendJson(res, 500, { error: error.message });
      }
    }

    if (req.method === 'POST' && url.pathname === '/api/escort/create') {
      try {
        const payload = await readJsonBody(req).catch(() => ({}));
        const escorterPort = Number(payload.escorterPort) || config.escortEscorterPort || 8095;
        const attackerPort = Number(payload.attackerPort) || config.escortAttackerPort || 8096;
        if (escorterPort === attackerPort) return sendJson(res, 400, { error: 'Ports must be different' });
        const sessionFile = path.join('/tmp/opencode', `smdr-escort-${Date.now()}.json`);
        // initialize session
        config.escortSessionFile = sessionFile;
        const state = escortDefaultState();
        saveEscortSession(state);

        const host = String(req.headers.host || `localhost:${config.port}`).split(':')[0] || 'localhost';
        const proto = protocol;
        const escorterUrl = `${proto}://${host}:${escorterPort}/`;
        const attackerUrl = `${proto}://${host}:${attackerPort}/`;

        const spawnInstance = (role, port) => {
          const env = {
            ...process.env,
            PORT: String(port),
            ESCORT_MODE: role,
            ESCORT_SESSION_FILE: sessionFile,
            ESCORT_ESCORTER_PORT: String(escorterPort),
            ESCORT_ATTACKER_PORT: String(attackerPort),
            ESCORT_ESCORTER_URL: escorterUrl,
            ESCORT_ATTACKER_URL: attackerUrl,
            SMDR_CAMERA_MAVLINK_PORT: String((config.cameraMavlinkPort || 14690) + (role === 'attacker' ? 2 : 1)),
          };
          const child = spawn(process.execPath, [path.join(here, 'server.js')], {
            env,
            detached: true,
            stdio: 'ignore',
            cwd: here,
          });
          child.unref();
          return child.pid;
        };

        const escorterPid = spawnInstance('escorter', escorterPort);
        const attackerPid = spawnInstance('attacker', attackerPort);

        return sendJson(res, 200, {
          ok: true,
          sessionFile,
          escorter: { port: escorterPort, url: escorterUrl, pid: escorterPid },
          attacker: { port: attackerPort, url: attackerUrl, pid: attackerPid },
          goal: ESCORT_GOAL,
          escortStart: ESCORT_START,
        });
      } catch (error) {
        console.error('[smdr] escort create failed:', error);
        return sendJson(res, 500, { error: error.message });
      }
    }

    return serveStatic(req, res);
  },
});


startCameraMavlinkListener();
setupWebSocketServer(server);

setInterval(() => { try { savePlayersState(); } catch {} }, 10000);
function shutdownSaveAndExit(signal) {
  try { console.log(`[smdr] saving player state on ${signal}`); } catch {}
  try { savePlayersState(); } catch {}
  process.exit(0);
}
process.on('SIGINT', () => shutdownSaveAndExit('SIGINT'));
process.on('SIGTERM', () => shutdownSaveAndExit('SIGTERM'));

server.listen(config.port, () => {
  console.log(`[smdr] Super Mega Drone RPG listening on ${protocol} port ${config.port}`);
  console.log(`[smdr] Assets dir: ${config.assetsDir}`);
  console.log(`[smdr] Camera MAVLink listen: udp://0.0.0.0:${config.cameraMavlinkPort} (extra host for drones: ${config.cameraMavlinkHost})`);
});
