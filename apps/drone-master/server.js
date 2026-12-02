import { createWebServer } from '../common/ssl.js';
import net from 'node:net';
import { spawn } from 'node:child_process';
import { randomUUID } from 'node:crypto';
import { WebSocketServer } from 'ws';
import { readFile, readdir, writeFile } from 'node:fs/promises';
import { readFileSync, readdirSync, writeFileSync, unlinkSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import path from 'node:path';
import { startGazeboWorldContainer } from './gazebo.js';
import { Px4Telemetry } from './px4-telemetry.js';

const here = path.dirname(fileURLToPath(import.meta.url));

const config = {
  port: Number(process.env.PORT || 8081),
  sslKeyPath: process.env.SSL_KEY_PATH || '',
  sslCertPath: process.env.SSL_CERT_PATH || '',
  world: process.env.GZ_WORLD || 'Oulu_market_square',
  worldSdf: process.env.GZ_WORLD_SDF || '',
  assetsDir: process.env.SIMULATOR_ASSETS_PATH || '/opt/simulator/assets',
  gazeboContainerName: process.env.GAZEBO_CONTAINER_NAME || 'simulator-gazebo-1',
  gazeboRuntimeImage: process.env.GAZEBO_RUNTIME_IMAGE || 'simulator-gazebo:local',
  simulatorAssetsHostPath: process.env.SIMULATOR_ASSETS_HOST_PATH || '',
  simulatorLogsHostPath: process.env.SIMULATOR_LOGS_HOST_PATH || '',
  gazeboGui: String(process.env.GAZEBO_GUI || 'false').toLowerCase() === 'true',
  display: process.env.DISPLAY || '',
  gzPartition: process.env.GZ_PARTITION || 'oulu-simulation',
  // Map bounds in Gazebo world coordinates (meters). Used to project
  // Gazebo (x, y) positions onto the 2D map image / local map frame.
  mapMinX: Number(process.env.MAP_MIN_X || 0),
  mapMinY: Number(process.env.MAP_MIN_Y || 0),
  mapMaxX: Number(process.env.MAP_MAX_X || 1650),
  mapMaxY: Number(process.env.MAP_MAX_Y || 1250),
  // GPS bounds for the interactive MapLibre map. When provided, Gazebo (x,y)
  // is linearly mapped into this rectangle and the map is constrained to it.
  // Defaults expanded by ~20m on each side around the requested area.
  mapSwLat: Number(process.env.MAP_SW_LAT || 65.0194350),
  mapSwLon: Number(process.env.MAP_SW_LON || 25.4902060),
  mapNeLat: Number(process.env.MAP_NE_LAT || 65.0303650),
  mapNeLon: Number(process.env.MAP_NE_LON || 25.5249320),
  mapCenterLat: Number(process.env.MAP_CENTER_LAT || process.env.MAP_ORIGIN_LAT || 65.0249000),
  mapCenterLon: Number(process.env.MAP_CENTER_LON || process.env.MAP_ORIGIN_LON || 25.5075690),
  mapZoom: Number(process.env.MAP_ZOOM || 15),
  px4Directory: process.env.PX4_DIR || '/opt/PX4-Autopilot',
  logDir: process.env.LOG_DIR || '/var/log/oulu-simulation',
  lastSimRunLogsHostDir: process.env.LAST_SIM_RUN_LOG_HOST_DIR || '',
  dronePollMs: Number(process.env.DRONE_POLL_MS || 1000),
  qgcHost: process.env.QGC_HOST || '127.0.0.1',
  Image: process.env.DRONE_IMAGE || 'simulator-drone',
  walkerImage: process.env.WALKER_IMAGE || process.env.DRONE_IMAGE || 'simulator-drone',
  walkerBasePort: Number(process.env.WALKER_BASE_PORT || 8090),
};

let protocol = 'http';

function xmlValue(xml, tag, fallback = null) {
  const match = new RegExp(`<${tag}>([\\s\\S]*?)</${tag}>`, 'i').exec(xml);
  return match ? match[1].trim() : fallback;
}

function configureMapFromWorld(worldSdf = config.worldSdf) {
  if (!worldSdf) return false;
  config.worldSdf = worldSdf;
  let sdf;
  try {
    sdf = readFileSync(config.worldSdf, 'utf8');
  } catch (error) {
    console.warn(`[mapConfig] Could not read GZ_WORLD_SDF ${config.worldSdf}: ${error.message}; using configured fallback bounds.`);
    return false;
  }

  const spherical = /<spherical_coordinates>([\s\S]*?)<\/spherical_coordinates>/i.exec(sdf)?.[1];
  const terrain = /<visual\s+name=["']ground_visual["'][\s\S]*?<heightmap>([\s\S]*?)<\/heightmap>/i.exec(sdf)?.[1]
    || /<heightmap>([\s\S]*?)<\/heightmap>/i.exec(sdf)?.[1];
  if (!spherical || !terrain) {
    console.warn(`[mapConfig] ${config.worldSdf} has no spherical origin or heightmap; using configured fallback bounds.`);
    return false;
  }
  config.world = /<world\b[^>]*\bname=["']([^"']+)["']/i.exec(sdf)?.[1] || path.basename(worldSdf, path.extname(worldSdf));

  const originLat = Number(xmlValue(spherical, 'latitude_deg'));
  const originLon = Number(xmlValue(spherical, 'longitude_deg'));
  const elevation = Number(xmlValue(spherical, 'elevation', '0'));
  const heading = Number(xmlValue(spherical, 'heading_deg', '0')) * Math.PI / 180;
  // The heightmap element can nest a <texture> with its own scalar <size>, and
  // XML comments may reference <pos>. Strip those so the heightmap's own
  // <size> / <pos> are extracted instead of nested or commented-out values.
  const cleanTerrain = terrain
    .replace(/<!--[\s\S]*?-->/g, '')
    .replace(/<texture[\s\S]*?<\/texture>/gi, '');
  const size = xmlValue(cleanTerrain, 'size', '').split(/\s+/).map(Number);
  const pos = xmlValue(cleanTerrain, 'pos', '0 0 0').split(/\s+/).map(Number);
  if (![originLat, originLon, elevation, heading, ...size, ...pos].every(Number.isFinite) || size.length < 2 || pos.length < 2 || size[0] <= 0 || size[1] <= 0) {
    console.warn(`[mapConfig] Could not parse geographic terrain bounds from ${config.worldSdf}; using configured fallback bounds.`);
    return false;
  }

  // SDF heightmaps are centered on their <pos>; derive the simulated XY extent.
  const centerX = pos[0];
  const centerY = pos[1];
  config.mapMinX = centerX - size[0] / 2;
  config.mapMaxX = centerX + size[0] / 2;
  config.mapMinY = centerY - size[1] / 2;
  config.mapMaxY = centerY + size[1] / 2;

  // The generated world uses ENU axes. Convert local east/north offsets to
  // geographic coordinates using WGS84 radii at the spherical origin.
  const latRad = originLat * Math.PI / 180;
  const sinLat = Math.sin(latRad);
  const eccentricitySquared = 6.69437999014e-3;
  const denominator = Math.sqrt(1 - eccentricitySquared * sinLat * sinLat);
  const primeVertical = 6378137 / denominator;
  const meridional = 6378137 * (1 - eccentricitySquared) / denominator ** 3;
  config.mapPrimeVertical = primeVertical;
  config.mapMeridional = meridional;
  config.mapLatRad = latRad;
  const toGps = (x, y) => {
    const east = x * Math.cos(heading) - y * Math.sin(heading);
    const north = x * Math.sin(heading) + y * Math.cos(heading);
    return {
      lat: originLat + north / (meridional + elevation) * 180 / Math.PI,
      lon: originLon + east / ((primeVertical + elevation) * Math.cos(latRad)) * 180 / Math.PI,
    };
  };
  const corners = [
    toGps(config.mapMinX, config.mapMinY), toGps(config.mapMinX, config.mapMaxY),
    toGps(config.mapMaxX, config.mapMinY), toGps(config.mapMaxX, config.mapMaxY),
  ];
  const center = toGps(centerX, centerY);
  config.mapSwLat = Math.min(...corners.map((point) => point.lat));
  config.mapNeLat = Math.max(...corners.map((point) => point.lat));
  config.mapSwLon = Math.min(...corners.map((point) => point.lon));
  config.mapNeLon = Math.max(...corners.map((point) => point.lon));
  config.mapCenterLat = center.lat;
  config.mapCenterLon = center.lon;
  config.mapHeading = heading;
  config.mapOriginLat = originLat;
  config.mapOriginLon = originLon;
  config.mapElevation = elevation;
  config.mapFootprint = {
    type: 'Polygon',
    coordinates: [[
      [corners[0].lon, corners[0].lat],
      [corners[2].lon, corners[2].lat],
      [corners[3].lon, corners[3].lat],
      [corners[1].lon, corners[1].lat],
      [corners[0].lon, corners[0].lat],
    ]],
  };

  const footprintPath = path.join(path.dirname(config.worldSdf), 'world_footprint.geojson');
  try {
    const stored = JSON.parse(readFileSync(footprintPath, 'utf8'));
    const geometry = stored.type === 'Feature' ? stored.geometry : stored;
    const ring = geometry?.type === 'Polygon' ? geometry.coordinates?.[0] : null;
    if (Array.isArray(ring) && ring.length >= 4 && ring.every((point) => Array.isArray(point)
        && point.length >= 2 && Number.isFinite(Number(point[0])) && Number.isFinite(Number(point[1])))) {
      config.mapFootprint = { type: 'Polygon', coordinates: [ring] };
      const longitudes = ring.map((point) => Number(point[0]));
      const latitudes = ring.map((point) => Number(point[1]));
      config.mapSwLon = Math.min(...longitudes);
      config.mapNeLon = Math.max(...longitudes);
      config.mapSwLat = Math.min(...latitudes);
      config.mapNeLat = Math.max(...latitudes);
      config.mapCenterLon = (config.mapSwLon + config.mapNeLon) / 2;
      config.mapCenterLat = (config.mapSwLat + config.mapNeLat) / 2;
      config.hasSelectedFootprint = true;
      console.log(`[mapConfig] Loaded selected geographic footprint from ${footprintPath}`);
    } else {
      console.warn(`[mapConfig] Invalid polygon in ${footprintPath}; showing the terrain rectangle instead.`);
    }
  } catch (error) {
    if (error.code !== 'ENOENT') console.warn(`[mapConfig] Could not read ${footprintPath}: ${error.message}`);
  }
  console.log(`[mapConfig] ${config.world}: ${config.mapMaxX - config.mapMinX}m x ${config.mapMaxY - config.mapMinY}m terrain at ${config.mapCenterLat.toFixed(7)}, ${config.mapCenterLon.toFixed(7)}`);
  return true;
}

/**
 * Convert Gazebo world (ENU) meters to geographic (lat, lon) using the
 * world's spherical-coordinate origin stored in config.
 * @param {number} x - Gazebo East (m)
 * @param {number} y - Gazebo North (m)
 * @returns {{lat:number, lon:number}|null}
 */
function gazeboToGps(x, y) {
  const originLat = config.mapOriginLat;
  const originLon = config.mapOriginLon;
  const elevation = config.mapElevation;
  const heading = config.mapHeading;
  const latRad = config.mapLatRad;
  const primeVertical = config.mapPrimeVertical;
  const meridional = config.mapMeridional;
  if (originLat == null || originLon == null || latRad == null) return null;
  const east = x * Math.cos(heading) - y * Math.sin(heading);
  const north = x * Math.sin(heading) + y * Math.cos(heading);
  return {
    lat: originLat + north / (meridional + elevation) * 180 / Math.PI,
    lon: originLon + east / ((primeVertical + elevation) * Math.cos(latRad)) * 180 / Math.PI,
  };
}

function gpsToGazebo(lat, lon) {
  const originLat = config.mapOriginLat;
  const originLon = config.mapOriginLon;
  const elevation = config.mapElevation;
  const heading = config.mapHeading;
  const latRad = config.mapLatRad;
  const primeVertical = config.mapPrimeVertical;
  const meridional = config.mapMeridional;
  if (originLat == null || originLon == null || latRad == null) return null;
  const north = (lat - originLat) * (meridional + elevation) * Math.PI / 180;
  const east = (lon - originLon) * ((primeVertical + elevation) * Math.cos(latRad)) * Math.PI / 180;
  return {
    x: east * Math.cos(heading) + north * Math.sin(heading),
    y: -east * Math.sin(heading) + north * Math.cos(heading),
  };
}

function listGeoreferencedWorlds() {
  const worlds = [];
  const walk = (directory) => {
    let entries;
    try { entries = readdirSync(directory, { withFileTypes: true }); } catch { return; }
    for (const entry of entries) {
      const filename = path.join(directory, entry.name);
      if (entry.isDirectory()) walk(filename);
      else if (entry.isFile() && /\.(sdf|world)$/i.test(entry.name)) {
        try {
          const xml = readFileSync(filename, 'utf8');
          const spherical = /<spherical_coordinates>([\s\S]*?)<\/spherical_coordinates>/i.exec(xml)?.[1];
          const terrain = /<heightmap>([\s\S]*?)<\/heightmap>/i.exec(xml)?.[1];
          const latText = xmlValue(spherical || '', 'latitude_deg');
          const lonText = xmlValue(spherical || '', 'longitude_deg');
          const lat = Number(latText);
          const lon = Number(lonText);
          const size = xmlValue(terrain || '', 'size', '').split(/\s+/).map(Number);
          if (!spherical || !terrain || latText === null || lonText === null || !Number.isFinite(lat) || !Number.isFinite(lon)
              || lat < -90 || lat > 90 || lon < -180 || lon > 180 || size.length < 2
              || !size.slice(0, 2).every((n) => Number.isFinite(n) && n > 0)) continue;
          const worldName = /<world\b[^>]*\bname=["']([^"']+)["']/i.exec(xml)?.[1] || path.basename(filename, path.extname(filename));
          worlds.push({ path: path.relative(config.assetsDir, filename).split(path.sep).join('/'), name: worldName, label: path.relative(config.assetsDir, filename).split(path.sep).join('/') });
        } catch { /* Ignore unreadable or malformed world files. */ }
      }
    }
  };
  walk(config.assetsDir);
  return worlds.sort((a, b) => a.label.localeCompare(b.label));
}

const availableWorlds = listGeoreferencedWorlds();
const requestedWorld = config.worldSdf && path.resolve(config.worldSdf);
const selectedInitialWorld = requestedWorld
  ? (availableWorlds.find((world) => path.resolve(config.assetsDir, world.path) === requestedWorld) || null)
  : null;
let selectedWorldPath = selectedInitialWorld?.path || '';
if (selectedInitialWorld) {
  config.worldSdf = path.join(config.assetsDir, selectedInitialWorld.path);
  config.world = selectedInitialWorld.name;
} else if (requestedWorld) {
  config.worldSdf = requestedWorld;
  // Keep env/default world name; configureMapFromWorld may refine it from the SDF.
} else {
  config.worldSdf = '';
  config.world = '';
}
let worldHasGeographicTerrain = config.worldSdf ? configureMapFromWorld() : false;

// Full path to the gz CLI (available in the drone-master container image)
const GZ_BIN = process.env.GZ_BIN || '/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz';
const GZ_ENV = 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1 || true; source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh >/dev/null 2>&1 || true; export LD_LIBRARY_PATH=/opt/ros/jazzy/opt/gz_sim_vendor/lib:/opt/ros/jazzy/opt/gz_transport_vendor/lib:/opt/ros/jazzy/opt/gz_msgs_vendor/lib:/opt/ros/jazzy/opt/gz_gui_vendor/lib:${LD_LIBRARY_PATH:-}';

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

// Camera metadata for map visualization (top-down view cone).
// hfov/range come from the mono_cam sensor override; mount pitch/yaw are relative to base_link.
const CAMERA_MODEL_CONFIG = {
  x500_mono_cam: { hfovRad: 1.74, rangeM: 100, mountPitchDeg: 0, mountYawDeg: 0 },
  x500_mono_cam_down: { hfovRad: 1.74, rangeM: 100, mountPitchDeg: 90, mountYawDeg: 0 },
};

// ---------------------------------------------------------------------------
// Clickable spawn spots on the map (Gazebo world coordinates, meters).
// ---------------------------------------------------------------------------
const fallbackMapSpots = [
  { id: 'north-west', label: 'North-West Corner', x: 5, y: 20, z: 30 },
  { id: 'north-east', label: 'North-East Corner', x: 3, y: 1090, z: 6 },
  { id: 'south-east', label: 'South-East Corner', x: 1596, y: 1184, z: 11 },
  { id: 'bridge-center', label: 'Bridge Center', x: 841.0350, y: 320.3300, z: 2.5 },
];

function createMapSpots() {
  return config.hasSelectedFootprint ? [
  { id: 'terrain-launch', label: 'Terrain Launch Point', x: 0, y: 0, z: 10 },
] : worldHasGeographicTerrain ? [
  { id: 'north-west', label: 'North-West Area', x: config.mapMinX + 15, y: config.mapMaxY - 15, z: 10 },
  { id: 'north-east', label: 'North-East Area', x: config.mapMaxX - 15, y: config.mapMaxY - 15, z: 10 },
  { id: 'south-east', label: 'South-East Area', x: config.mapMaxX - 15, y: config.mapMinY + 15, z: 10 },
  { id: 'south-west', label: 'South-West Area', x: config.mapMinX + 15, y: config.mapMinY + 15, z: 10 },
  { id: 'center', label: 'Area Center', x: (config.mapMinX + config.mapMaxX) / 2, y: (config.mapMinY + config.mapMaxY) / 2, z: 10 },
  ] : fallbackMapSpots;
}
let mapSpots = selectedWorldPath ? createMapSpots() : [];

// ---------------------------------------------------------------------------
// In-memory drone registry.
// ---------------------------------------------------------------------------
const drones = new Map(); // model -> droneEntry
const actors = new Map(); // actorId -> actorEntry
let nextDroneInstance = 0;
let nextActorInstance = 0;
const droneOperations = new Map(); // droneId -> Promise (in-flight spawn/command)
const ptyBridges = new Map(); // droneId -> PtyBridge instance
const telemetryClients = new Map(); // droneId -> Px4Telemetry instance
let gazeboDroneCountCache = 0;
let lastLoggedPx4ContainerSignature = null;
let lastLoggedGazeboEntitySignature = null;

// Latest poses queried directly from Gazebo (keyed by model/droneId name)
const latestPoses = new Map();
const lastDronePositionLogAt = new Map();
const lastDronePoseQueryErrors = new Map();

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
  } catch (error) {
    if (!/No such container|is not running/i.test(error.message || '')) {
      console.warn(`[stopAndRemoveContainer] stop ${name}: ${error.message}`);
    }
  }
  try {
    await runDocker(['rm', '-f', name]);
  } catch (error) {
    if (!/No such container|already in progress|removal of container/i.test(error.message || '')) {
      console.warn(`[stopAndRemoveContainer] rm ${name}: ${error.message}`);
    }
  }
}

async function startGazeboForSelectedWorld(worldSdf, worldName) {
  console.log(`[gazebo] Starting ${config.gazeboContainerName} with world=${worldName} sdf=${worldSdf}`);
  const result = await startGazeboWorldContainer({
    containerName: config.gazeboContainerName,
    image: config.gazeboRuntimeImage,
    worldSdf,
    worldName,
    partition: config.gzPartition,
    hostAssetsPath: config.simulatorAssetsHostPath,
    hostLogsPath: config.simulatorLogsHostPath,
    hostLastSimRunLogsPath: config.lastSimRunLogsHostDir,
    gui: config.gazeboGui,
    display: config.display,
    labels: { 'com.simulator.managed-by': 'drone-master', 'com.simulator.world': worldName },
  });
  console.log(`[gazebo] Started ${result.containerName} (${result.containerId})`);
  return result;
}

function shellQuote(value) {
  return `'${String(value).replace(/'/g, `'\\''`)}'`;
}

/**
 * PTY/shell bridge to a PX4 container.
 *
 * Spawns `docker exec -t <container> tail -f <logFile>` so we get a PTY
 * stream of PX4's console output. Lines are emitted via the `line` event.
 * We detect "ready for takeoff" to know that PX4 has attached and completed startup.
 */
class PtyBridge {
  constructor(containerName, logFile) {
    this.containerName = containerName;
    this.logFile = logFile;
    this.process = null;
    this.buffer = '';
    this.readyResolver = null;
    this.readyRejecter = null;
    this.readyComplete = false;
    this.readyError = null;
    this.readyPromise = new Promise((resolve, reject) => {
      this.readyResolver = resolve;
      this.readyRejecter = reject;
    });
    // Prevent unhandled rejection when stop() rejects before/without a waiter.
    this.readyPromise.catch(() => {});
    this.lineListeners = [];
    this.ended = false;
  }

  start() {
    this.process = spawn('docker', [
      'exec', '-t', this.containerName,
      'tail', '-n', '+1', '-f', this.logFile,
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
    if (this.readyResolver && /ready for takeoff/i.test(line)) {
      this.readyComplete = true;
      this.readyResolver();
      this.readyResolver = null;
      this.readyRejecter = null;
    } else if (this.readyRejecter && /PX4 did not reach.*ready for takeoff/i.test(line)) {
      this.readyError = new Error(line.trim());
      this.readyRejecter(this.readyError);
      this.readyResolver = null;
      this.readyRejecter = null;
    }
  }

  onLine(listener) {
    this.lineListeners.push(listener);
  }

  /**
   * Waits until PX4 prints "ready for takeoff".
   */
  waitForReady(timeoutMs = 180000) {
    if (this.readyComplete) return Promise.resolve();
    if (this.readyError) return Promise.reject(this.readyError);
    const timeout = new Promise((_, reject) => {
      const timer = setTimeout(() => reject(new Error('Timed out waiting for PX4 "ready for takeoff"')), timeoutMs);
      this.readyPromise.then(() => clearTimeout(timer), () => clearTimeout(timer));
    });
    return Promise.race([this.readyPromise, timeout]);
  }

  stop() {
    if (!this.readyComplete && this.readyRejecter) {
      this.readyError = new Error('PX4 console bridge stopped before the drone became ready');
      this.readyRejecter(this.readyError);
      this.readyResolver = null;
      this.readyRejecter = null;
    }
    if (this.process) {
      try { this.process.stdin.end(); } catch { /* ignore */ }
      try { this.process.kill('SIGTERM'); } catch { /* ignore */ }
      this.process = null;
    }
  }
}

/**
 * Send a single command line into the PX4 shell via the drone's TCP command relay.
 * The relay listens on TCP_COMMAND_PORT (9999 + instance*10) inside the drone
 * container and forwards commands to PX4's PTY FIFO.
 */
async function sendPx4Command(containerName, command, instance) {
  const tcpCommandPort = 9999 + Number(instance) * 10;
  const payload = String(command).endsWith('\n') ? String(command) : `${String(command)}\n`;
  await new Promise((resolve, reject) => {
    const socket = net.createConnection({ host: '127.0.0.1', port: tcpCommandPort }, () => {
      socket.end(payload, 'utf8');
    });
    const timeout = setTimeout(() => {
      socket.destroy();
      reject(new Error(`Timed out sending PX4 command to ${containerName} on 127.0.0.1:${tcpCommandPort}`));
    }, 3000);
    socket.on('close', () => { clearTimeout(timeout); resolve(); });
    socket.on('error', (error) => {
      clearTimeout(timeout);
      reject(new Error(`Failed to send PX4 command to ${containerName} on 127.0.0.1:${tcpCommandPort}: ${error.message}`));
    });
  });
}



/**
 * Start a PX4 SITL container for a drone at a given Gazebo pose.
 */



function checkDroneContainers() {
}

async function startPx4Container(instance, model, x, y, z, droneId, yawRad = 0) {
  const containerName = `simulator-drone-${instance}`;
  const pose = `${x},${y},${z},0,0,${yawRad}`;

  if (!path.isAbsolute(config.lastSimRunLogsHostDir)) {
    throw new Error('LAST_SIM_RUN_LOG_HOST_DIR must be an absolute host path so spawned PX4 logs can be saved.');
  }

  console.log(`[startPx4Container] Starting container ${containerName} for ${droneId} at pose ${pose}`);
  console.log(`[startPx4Container]   model=${model}, gazeboModelName=${model}_${instance}, QGC_HOST=${config.qgcHost}`);
  console.log(`[startPx4Container]   VIDEO_INPUT_PORT=${5600 + instance * 10}, VIDEO_OUTPUT_PORT=${5601 + instance * 10}, TCP_COMMAND_PORT=${9999 + instance * 10}, MAVLINK_LOCAL_PORT=${18571 + instance * 10}, MAVLINK_REMOTE_PORT=${14550 + instance * 10}, MAV_SYS_ID=${instance + 1}`);

  if (await containerExists(containerName)) {
    console.log(`[startPx4Container] Container ${containerName} already exists, removing it first`);
    await stopAndRemoveContainer(containerName);
  }

  const gazeboModelName = `${model}_${instance}`;

  // Assign unique ports per drone instance to avoid conflicts on host network.
  // GstCameraSystem (Gazebo) allocates camera UDP stream ports sequentially from 5600
  // in camera-appearance order, so spawned drone overlays must listen on 5600+instance.
  const videoInputPort = 5600 + instance;
  const videoOutputPort = 5600 + instance;
  const tcpCommandPort = 9999 + instance * 10;
  const mavlinkLocalPort = 18571 + instance * 10;

  // MAV_SYS_ID must be unique per drone on the MAVLink network (1-250).
  // instance+1 mirrors PX4's own convention and avoids ID 0 (broadcast).
  const mavSysId = instance + 1;

  // ---------------------------------------------------------------------------
  // Geofence note: the map boundary polygon is no longer passed as
  // GFENCE_* Docker env vars (PX4 has no such parameters). It is uploaded
  // over the MAVLink mission protocol (MAV_MISSION_TYPE_FENCE) from the
  // per-drone telemetry client after PX4 reports "ready for takeoff".
  // ---------------------------------------------------------------------------

  await runDocker([
    'run', '-d',
    '--entrypoint', '/opt/simulator/apps/drone/entrypoint.sh',
    '--name', containerName,
    '--network', 'host',
    '-v', `${config.lastSimRunLogsHostDir}:/var/log/last_sim_run_logs:rw`,
    '-e', `CRASH_MONITOR_ENABLED=${false}`,
    '-e', `DRONE_NAME=${droneId}`,
    '-e', `DRONE_MODEL=${model}`,
    '-e', `DRONE_INSTANCE=${instance}`,
    '-e', `MAV_SYS_ID=${mavSysId}`,
    '-e', `PX4_GZ_MODEL_POSE=${pose}`,
    '-e', `PX4_GZ_MODEL=${model}`,
    '-e', `DRONE_GAZEBO_MODEL_NAME=${gazeboModelName}`,
    '-e', `GZ_PARTITION=${process.env.GZ_PARTITION || 'oulu-simulation'}`,
    '-e', `GZ_WORLD=${config.world}`,
    '-e', `VIDEO_INPUT_PORT=${videoInputPort}`,
    '-e', `VIDEO_OUTPUT_PORT=${videoOutputPort}`,
    '-e', `TCP_COMMAND_PORT=${tcpCommandPort}`,
    '-e', `MAVLINK_LOCAL_PORT=${mavlinkLocalPort}`,
    '-e', `QGC_HOST=${config.qgcHost}`,
    '-e', 'LAST_SIM_RUN_LOG_DIR=/var/log/last_sim_run_logs',
    '-e', `DRONE_MASTER_URL=${protocol}://127.0.0.1:${config.port}`,
    config.Image,
  ]);

  console.log(`[startPx4Container] Docker container ${containerName} created and started`);
  return containerName;
}

async function startWalkerContainer(instance, actorId, x, y, z) {
  const containerName = `simulator-walker-${instance}`;
  const walkerPort = config.walkerBasePort + instance;
  if (!path.isAbsolute(config.lastSimRunLogsHostDir)) {
    throw new Error('LAST_SIM_RUN_LOG_HOST_DIR must be an absolute host path so walker logs can be saved.');
  }
  if (await containerExists(containerName)) {
    await stopAndRemoveContainer(containerName);
  }
  const env = [
    '-e', `WALKER_ACTOR_ID=${actorId}`,
    '-e', `WALKER_PORT=${walkerPort}`,
    '-e', `WALKER_SPAWN_X=${x}`,
    '-e', `WALKER_SPAWN_Y=${y}`,
    '-e', `WALKER_SPAWN_Z=${z}`,
    '-e', `GZ_PARTITION=${process.env.GZ_PARTITION || 'oulu-simulation'}`,
    '-e', `GZ_WORLD=${config.world}`,
    '-e', `MAP_ORIGIN_LAT=${config.mapOriginLat ?? ''}`,
    '-e', `MAP_ORIGIN_LON=${config.mapOriginLon ?? ''}`,
    '-e', `MAP_ELEVATION=${config.mapElevation ?? 0}`,
    '-e', `MAP_HEADING=${config.mapHeading ?? 0}`,
    '-e', `MAP_MIN_X=${config.mapMinX}`,
    '-e', `MAP_MAX_X=${config.mapMaxX}`,
    '-e', `MAP_MIN_Y=${config.mapMinY}`,
    '-e', `MAP_MAX_Y=${config.mapMaxY}`,
    '-e', `OSRM_URL=${process.env.OSRM_URL || 'https://router.project-osrm.org'}`,
    '-e', 'LAST_SIM_RUN_LOG_DIR=/var/log/last_sim_run_logs',
    '-e', `DRONE_MASTER_URL=${protocol}://127.0.0.1:${config.port}`,
  ];
  await runDocker([
    'run', '-d',
    '--entrypoint', '/opt/simulator/apps/walker/entrypoint.sh',
    '--name', containerName,
    '--network', 'host',
    '-v', `${config.lastSimRunLogsHostDir}:/var/log/last_sim_run_logs:rw`,
    '-v', `${config.simulatorLogsHostPath || path.resolve('./logs')}:/var/log/oulu-simulation:rw`,
    ...env,
    config.walkerImage,
  ]);
  console.log(`[startWalkerContainer] Started ${containerName} for ${actorId} on port ${walkerPort}`);
  return { containerName, walkerPort };
}

/**
 * Upload the map-boundary geofence polygon to a drone's PX4 via MAVLink.
 * The polygon is the Gazebo map rectangle projected to WGS84 lat/lon using
 * the world's geographic reference. The drone's home (spawn) position is
 * guaranteed to be inside because spawn points are validated against the
 * same map bounds (see beginSpawnDrone).
 * @param {string} droneId
 * @param {Px4Telemetry} telemetry
 * @param {number} spawnX - Gazebo X (m) of the drone's home position
 * @param {number} spawnY - Gazebo Y (m) of the drone's home position
 * @param {number} spawnZ - Gazebo Z (m) of the drone's home position
 */
async function uploadGeofenceForDrone(droneId, telemetry, spawnX, spawnY, spawnZ) {
  if (!config.mapOriginLat || !config.mapOriginLon) {
    console.error(`[geofence] ${droneId}: no geographic reference configured; cannot upload fence`);
    return;
  }

  // Project the Gazebo map rectangle corners onto WGS84 lat/lon.
  const sw = gazeboToGps(config.mapMinX, config.mapMinY);
  const se = gazeboToGps(config.mapMaxX, config.mapMinY);
  const ne = gazeboToGps(config.mapMaxX, config.mapMaxY);
  const nw = gazeboToGps(config.mapMinX, config.mapMaxY);

  if (!sw || !se || !ne || !nw) {
    console.error(`[geofence] ${droneId}: failed to convert map bounds to geographic coordinates`);
    return;
  }

  const vertices = [
    { lat: sw.lat, lon: sw.lon, alt: 0 },
    { lat: se.lat, lon: se.lon, alt: 0 },
    { lat: ne.lat, lon: ne.lon, alt: 0 },
    { lat: nw.lat, lon: nw.lon, alt: 0 },
  ];

  // Verify home is inside the map bounds (PX4 rejects fences not containing home).
  const homeInside = spawnX >= config.mapMinX && spawnX <= config.mapMaxX
    && spawnY >= config.mapMinY && spawnY <= config.mapMaxY;
  if (!homeInside) {
    console.warn(`[geofence] ${droneId}: home (${spawnX.toFixed(2)},${spawnY.toFixed(2)}) outside map bounds; PX4 may reject the fence`);
  }

  const action = 3; // GF_ACTION = 3 = Return to Launch on breach

  try {
    const result = await telemetry.uploadGeofence(vertices, action);
    if (result.accepted) {
      console.log(`[geofence] ${droneId}: inclusion polygon uploaded and accepted by PX4`);
    }
  } catch (err) {
    console.error(`[geofence] ${droneId}: fence upload FAILED: ${err.message}`);
  }
}

async function readDronePose(droneId) {
  const modelCmd = `${GZ_ENV} && ${GZ_BIN} model -m ${shellQuote(droneId)} --pose`;
  try {
    const stdout = await runDocker(['exec', config.gazeboContainerName, 'bash', '-lc', modelCmd]);
    const output = stdout.trim();
    if (output && !/No model named/i.test(output)) {
      const nameMatch = output.match(/-\s*Name:\s*(\S+)/i);
      const poseMatch = output.match(/Pose\s*\[[^\]]+\]\s*\[[^\]]+\]\s*:\s*\[([^\]]+)\]\s*\[([^\]]+)\]/i);
      if (nameMatch && nameMatch[1] === droneId && poseMatch) {
        const xyz = poseMatch[1].trim().split(/[|\s]+/).map(Number);
        const rpy = poseMatch[2].trim().split(/[|\s]+/).map(Number);
        if (xyz.length === 3 && rpy.length === 3 && [...xyz, ...rpy].every(Number.isFinite)) {
          return {
            x: xyz[0], y: xyz[1], z: xyz[2],
            heading: (90 - rpy[2] * 180 / Math.PI + 360) % 360,
            updatedAt: new Date().toISOString(),
          };
        }
      }
    }
  } catch {
    // Fall through to topic-based pose lookup.
  }

  // Fallback for actors: read pose published by GazeboRosActorCommand plugin.
  const topic = `/actor/${droneId}/pose`;
  const topicCmd = `${GZ_ENV} && timeout 2s ${GZ_BIN} topic -t ${shellQuote(topic)} -m gz.msgs.Pose -e -n 1 2>/dev/null`;
  const topicOut = (await runDocker(['exec', config.gazeboContainerName, 'bash', '-lc', topicCmd])).trim();
  const num = (label) => {
    const m = topicOut.match(new RegExp(`${label}\\s*:\\s*([-+]?\\d*\\.?\\d+(?:[eE][-+]?\\d+)?)`));
    return m ? Number(m[1]) : NaN;
  };
  const x = num('x'); const y = num('y'); const z = num('z');
  const ox = (topicOut.match(/orientation[\s\S]*?x\s*:\s*([-+]?[\d.eE+-]+)/) || [])[1];
  const oy = (topicOut.match(/orientation[\s\S]*?y\s*:\s*([-+]?[\d.eE+-]+)/) || [])[1];
  const oz = (topicOut.match(/orientation[\s\S]*?z\s*:\s*([-+]?[\d.eE+-]+)/) || [])[1];
  const ow = (topicOut.match(/orientation[\s\S]*?w\s*:\s*([-+]?[\d.eE+-]+)/) || [])[1];
  if (![x, y].every(Number.isFinite)) {
    throw new Error(`Could not read pose for ${droneId} via model or actor topic`);
  }
  const zVal = Number.isFinite(z) ? z : 0;
  let yaw = 0;
  if ([ox, oy, oz, ow].every((v) => v !== undefined && Number.isFinite(Number(v)))) {
    const qxx = Number(ox), qyy = Number(oy), qzz = Number(oz), qww = Number(ow);
    const sinyCosp = 2 * (qww * qzz + qxx * qyy);
    const cosyCosp = 1 - 2 * (qyy * qyy + qzz * qzz);
    yaw = Math.atan2(sinyCosp, cosyCosp);
  }
  return {
    x, y, z: zVal,
    heading: (90 - yaw * 180 / Math.PI + 360) % 360,
    updatedAt: new Date().toISOString(),
  };
}

function applyPushedPoses() {
  let changed = false;
  for (const entry of drones.values()) {
    if (entry.status === 'stopping') continue;
    // If PX4 telemetry is connected, it is the authoritative position source
    // for the map; do not overwrite with Gazebo pose.
    const telemetry = telemetryClients.get(entry.droneId);
    if (telemetry && telemetry.connected) continue;
    const pose = latestPoses.get(entry.droneId);
    if (!pose) continue;
    entry.pose = { ...pose };
    changed = true;
  }
  for (const entry of actors.values()) {
    if (entry.status === 'stopping') continue;
    const pose = latestPoses.get(entry.actorId);
    if (!pose) continue;
    entry.pose = { ...pose };
    changed = true;
  }
  return changed;
}

function logDronePositions(now = Date.now()) {
  for (const entry of drones.values()) {
    const lastLoggedAt = lastDronePositionLogAt.get(entry.droneId) || 0;
    const telemetry = telemetryClients.get(entry.droneId);
    const telemetryPos = telemetry && telemetry.connected ? telemetry.position : null;
    const telemetryFresh = telemetryPos && telemetryPos.lat != null;
    const intervalMs = telemetryFresh ? 2000 : 15000;
    if (now - lastLoggedAt < intervalMs) continue;
    lastDronePositionLogAt.set(entry.droneId, now);

    const container = entry.containerName || 'unknown';
    const identity = `model=${entry.model} entity=${entry.droneId} instance=${entry.instance} container=${container}`;

    if (telemetryFresh) {
      const p = telemetryPos;
      console.log(`[dronePosition] ${identity} PX4 GPS=(${p.lat.toFixed(7)}, ${p.lon.toFixed(7)}, ${p.alt.toFixed(1)}m) hdg=${p.hdg?.toFixed(1)}°`);
    } else {
      const pose = latestPoses.get(entry.droneId);
      const updatedAt = pose?.updatedAt ? Date.parse(pose.updatedAt) : NaN;
      const poseIsFresh = pose && Number.isFinite(updatedAt) && now - updatedAt <= 10000;
      if (!poseIsFresh) {
        const age = Number.isFinite(updatedAt) ? `${Math.max(0, Math.round((now - updatedAt) / 1000))}s old` : 'not received';
        const queryError = lastDronePoseQueryErrors.get(entry.droneId);
        console.log(`[dronePosition] ${identity} Gazebo pose=${age}; ${queryError ? `gz model --pose error: ${queryError}` : 'waiting for PX4 telemetry or Gazebo pose'}`);
        continue;
      }
      const tx = (pose.x - config.mapMinX) / ((config.mapMaxX - config.mapMinX) || 1);
      const ty = (pose.y - config.mapMinY) / ((config.mapMaxY - config.mapMinY) || 1);
      const latitude = config.mapSwLat + ty * (config.mapNeLat - config.mapSwLat);
      const longitude = config.mapSwLon + tx * (config.mapNeLon - config.mapSwLon);
      console.log(`[dronePosition] ${identity} Gazebo=(${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}, ${pose.z.toFixed(2)}) m GPS=(${latitude.toFixed(7)}, ${longitude.toFixed(7)})`);
    }
  }
}

function logActorPositions(now = Date.now()) {
  for (const entry of actors.values()) {
    const lastLoggedAt = lastDronePositionLogAt.get(entry.actorId) || 0;
    if (now - lastLoggedAt < 2000) continue;
    const pose = latestPoses.get(entry.actorId);
    const updatedAt = pose?.updatedAt ? Date.parse(pose.updatedAt) : NaN;
    const poseIsFresh = pose && Number.isFinite(updatedAt) && now - updatedAt <= 10000;
    if (!poseIsFresh) continue;
    lastDronePositionLogAt.set(entry.actorId, now);
    const gps = gazeboToGps(pose.x, pose.y);
    const gpsText = gps ? `GPS=(${gps.lat.toFixed(7)}, ${gps.lon.toFixed(7)})` : 'GPS=(unavailable)';
    console.log(`[actorPosition] actor=${entry.actorId} model=${entry.model} Gazebo=(${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}, ${pose.z.toFixed(2)}) m ${gpsText} hdg=${Number(pose.heading || 0).toFixed(1)}°`);
  }
}

/**
 * Wait until Gazebo can report a pose for the drone model.
 */
async function waitForDronePose(droneId, deadlineMs) {
  const deadline = Date.now() + deadlineMs;
  let lastError;
  while (Date.now() < deadline) {
    try {
      const pose = await readDronePose(droneId);
      return pose;
    } catch (error) {
      lastError = error;
      await new Promise((resolve) => setTimeout(resolve, 200));
    }
  }
  throw new Error(`Gazebo did not report drone ${droneId} within ${deadlineMs / 1000} seconds${lastError ? `: ${lastError.message}` : ''}.`);
}

/**
 * Waits for PX4 to report "ready for takeoff" in its PTY output log.
 */
async function waitForPx4Ready(containerName, droneId, deadlineMs) {
  const logFile = `${config.logDir}/px4_pty_${droneId}.log`;
  const deadline = Date.now() + deadlineMs;
  let lastError;
  let loggedWaiting = false;
  while (Date.now() < deadline) {
    const entry = drones.get(droneId);
    if (entry?.telemetryConnected) {
      console.log(`[waitForPx4Ready] ${droneId}: Drone-master telemetry connected; not blocking on PX4 "ready for takeoff" log.`);
      return;
    }
    try {
      const content = await runDocker(['exec', containerName, 'cat', logFile]);
      if (/ready for takeoff/i.test(content)) {
        console.log(`[waitForPx4Ready] ${droneId}: PX4 is ready for takeoff in ${containerName}:${logFile}`);
        return;
      }
      if (!loggedWaiting && Date.now() > deadline - 120000) {
        console.log(`[waitForPx4Ready] ${droneId}: Still waiting for PX4 startup script... (${Math.floor((deadline - Date.now()) / 1000)}s remaining)`);
        loggedWaiting = true;
      }
    } catch (error) {
      lastError = error;
    }
    await new Promise((resolve) => setTimeout(resolve, 500));
  }
  const entry = drones.get(droneId);
  if (entry?.telemetryConnected) {
    console.log(`[waitForPx4Ready] ${droneId}: Timed out waiting for PX4 log, but telemetry is connected; continuing.`);
    return;
  }
  throw new Error(`PX4 did not become ready for takeoff within ${deadlineMs / 1000} seconds${lastError ? `: ${lastError.message}` : ''}.`);
}

// ---------------------------------------------------------------------------
// Drone lifecycle
// ---------------------------------------------------------------------------

function droneEntrySnapshot(entry) {
  const cameraCfg = CAMERA_MODEL_CONFIG[entry.model];
  const camera = cameraCfg ? {
    hfovRad: cameraCfg.hfovRad,
    rangeM: cameraCfg.rangeM,
    mountPitchDeg: cameraCfg.mountPitchDeg,
    mountYawDeg: cameraCfg.mountYawDeg,
    heading: entry.pose && Number.isFinite(Number(entry.pose.heading))
      ? (Number(entry.pose.heading) + cameraCfg.mountYawDeg + 360) % 360
      : null,
  } : null;
  return {
    model: entry.model,
    instance: entry.instance,
    droneId: entry.droneId,
    pose: entry.pose,
    status: entry.status,
    statusError: entry.statusError,
    containerName: entry.containerName,
    px4Ready: entry.px4Ready,
    telemetryConnected: Boolean(entry.telemetryConnected),
    lastCommand: entry.lastCommand,
    commandStatus: entry.commandStatus,
    target: entry.target || null,
    camera,
  };
}

function droneControlSnapshot() {
  const list = [...drones.values()].map(droneEntrySnapshot);
  return { available: list.some((e) => Boolean(e.pose)), drones: list };
}

function actorSnapshot(entry) {
  return {
    actorId: entry.actorId,
    model: entry.model,
    pose: entry.pose,
    status: entry.status,
    statusError: entry.statusError,
    path: Array.isArray(entry.path) ? entry.path : [],
    target: entry.target || null,
  };
}

function actorControlSnapshot() {
  return [...actors.values()].map(actorSnapshot);
}

function findActorPath(start, goal) {
  const minX = config.mapMinX, maxX = config.mapMaxX, minY = config.mapMinY, maxY = config.mapMaxY;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
  const s = { x: clamp(start.x, minX, maxX), y: clamp(start.y, minY, maxY) };
  const g = { x: clamp(goal.x, minX, maxX), y: clamp(goal.y, minY, maxY) };
  const resolution = 5;
  const cols = Math.max(1, Math.ceil((maxX - minX) / resolution)) + 1;
  const rows = Math.max(1, Math.ceil((maxY - minY) / resolution)) + 1;
  const toCell = (p) => ({
    cx: clamp(Math.round((p.x - minX) / resolution), 0, cols - 1),
    cy: clamp(Math.round((p.y - minY) / resolution), 0, rows - 1),
  });
  const fromCell = (cx, cy) => ({ x: minX + cx * resolution, y: minY + cy * resolution });
  const startCell = toCell(s);
  const goalCell = toCell(g);
  const key = (cx, cy) => cy * cols + cx;
  const dirs = [
    [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
    [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2],
  ];
  const open = [];
  const came = new Map();
  const gScore = new Map();
  const fScore = new Map();
  const h = (cx, cy) => Math.hypot(cx - goalCell.cx, cy - goalCell.cy);
  const startK = key(startCell.cx, startCell.cy);
  gScore.set(startK, 0);
  fScore.set(startK, h(startCell.cx, startCell.cy));
  open.push({ cx: startCell.cx, cy: startCell.cy, f: fScore.get(startK) });

  const popBest = () => {
    let bestIdx = 0;
    for (let i = 1; i < open.length; i++) if (open[i].f < open[bestIdx].f) bestIdx = i;
    return open.splice(bestIdx, 1)[0];
  };

  const closed = new Set();
  let found = false;
  let iterations = 0;
  const maxIterations = cols * rows * 4;
  while (open.length && iterations++ < maxIterations) {
    const cur = popBest();
    const ck = key(cur.cx, cur.cy);
    if (closed.has(ck)) continue;
    if (cur.cx === goalCell.cx && cur.cy === goalCell.cy) { found = true; break; }
    closed.add(ck);
    for (const [dx, dy, cost] of dirs) {
      const nx = cur.cx + dx;
      const ny = cur.cy + dy;
      if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) continue;
      const nk = key(nx, ny);
      if (closed.has(nk)) continue;
      const tentative = (gScore.get(ck) ?? Infinity) + cost;
      if (tentative < (gScore.get(nk) ?? Infinity)) {
        came.set(nk, ck);
        gScore.set(nk, tentative);
        const nf = tentative + h(nx, ny);
        fScore.set(nk, nf);
        open.push({ cx: nx, cy: ny, f: nf });
      }
    }
  }

  const path = [];
  if (found) {
    let ck = key(goalCell.cx, goalCell.cy);
    while (ck !== undefined) {
      const cx = ck % cols;
      const cy = Math.floor(ck / cols);
      path.push(fromCell(cx, cy));
      const prev = came.get(ck);
      if (prev === undefined) break;
      ck = prev;
    }
    path.reverse();
  } else {
    path.push(s, g);
  }

  // Ensure exact start/goal and remove redundant points
  if (path.length === 0) path.push(s, g);
  path[0] = { x: s.x, y: s.y };
  path[path.length - 1] = { x: g.x, y: g.y };
  const simplified = [path[0]];
  for (let i = 1; i < path.length - 1; i++) {
    const prev = simplified[simplified.length - 1];
    const cur = path[i];
    const next = path[i + 1];
    const ax = cur.x - prev.x, ay = cur.y - prev.y;
    const bx = next.x - cur.x, by = next.y - cur.y;
    const cross = ax * by - ay * bx;
    if (Math.abs(cross) > 1e-6) simplified.push(cur);
  }
  simplified.push(path[path.length - 1]);
  return simplified.map((p) => ({ x: Number(p.x.toFixed(3)), y: Number(p.y.toFixed(3)) }));
}

function beginSpawnActor(x, y, z = 0) {
  const pose = { x: Number(x), y: Number(y), z: Number(z) };
  if (!Object.values(pose).every(Number.isFinite)) {
    throw new Error('Actor position must contain finite x, y, and z coordinates.');
  }
  if (pose.x < config.mapMinX || pose.x > config.mapMaxX || pose.y < config.mapMinY || pose.y > config.mapMaxY) {
    throw new Error('Actor position is outside the configured Gazebo map bounds.');
  }

  const instance = nextActorInstance++;
  const actorId = `walker_${instance}`;
  const entry = {
    actorId,
    model: 'DoctorFemaleWalk',
    pose: null,
    spawnPose: { ...pose },
    status: 'spawning',
    statusError: null,
    walkerInstance: instance,
    walkerPort: config.walkerBasePort + instance,
    walkerContainerName: `simulator-walker-${instance}`,
    path: [],
    target: null,
  };
  actors.set(actorId, entry);
  broadcastDashboard();

  const operation = (async () => {
    try {
      await startWalkerContainer(instance, actorId, pose.x, pose.y, pose.z);
      // Wait for walker service to become ready
      const deadline = Date.now() + 120000;
      let ready = false;
      while (Date.now() < deadline) {
        try {
          const res = await fetch(`http://127.0.0.1:${entry.walkerPort}/state`, { signal: AbortSignal.timeout(2000) });
          if (res.ok) {
            const st = await res.json();
            if (st.pose) entry.pose = st.pose;
            if (st.status === 'ready') { ready = true; entry.status = 'ready'; break; }
            if (st.status === 'error') throw new Error(st.statusError || 'Walker failed to start');
          }
        } catch (e) {
          if (String(e?.message || '').includes('Walker failed')) throw e;
        }
        await new Promise((r) => setTimeout(r, 1000));
      }
      if (!ready) throw new Error('Walker service did not become ready in time');
      if (!entry.pose) entry.pose = { ...entry.spawnPose, heading: 0, updatedAt: new Date().toISOString() };
      broadcastDashboard();
      console.log(`[spawnActor] Walker ${actorId} ready at (${pose.x}, ${pose.y}, ${pose.z})`);
    } catch (error) {
      entry.status = 'error';
      entry.statusError = error.message;
      broadcastDashboard();
      console.error(`[spawnActor] Failed to create ${actorId}: ${error.message}`);
      throw error;
    }
  })();
  operation.catch(() => {});
  return { actorId, entry, operation };
}

async function deleteActor(actorId, opts = {}) {
  const entry = actors.get(actorId);
  const deregisterOnly = opts.deregisterOnly === true;
  if (!entry) {
    if (deregisterOnly) return { actorId, alreadyGone: true };
    throw new Error(`Actor ${actorId} is not registered.`);
  }
  if (entry.status === 'spawning' && !deregisterOnly) throw new Error(`Actor ${actorId} is still spawning.`);
  entry.status = 'stopping';
  broadcastDashboard();
  if (!deregisterOnly) {
    if (entry.walkerContainerName) {
      try { await stopAndRemoveContainer(entry.walkerContainerName); } catch (e) { console.warn(`[deleteActor] Failed to remove walker container ${entry.walkerContainerName}: ${e.message}`); }
    }
    try { await runGazeboRemove(actorId, 8); } catch (e) { console.warn(`[deleteActor] Failed to remove Gazebo actor ${actorId}: ${e.message}`); }
  }
  latestPoses.delete(actorId);
  lastDronePositionLogAt.delete(actorId);
  actors.delete(actorId);
  broadcastDashboard();
  console.log(`[deleteActor] ${deregisterOnly ? 'Deregistered' : 'Removed'} ${actorId}`);
  return { actorId };
}

function isInsideMapBounds(x, y) {
  return Number.isFinite(x) && Number.isFinite(y)
    && x >= config.mapMinX && x <= config.mapMaxX
    && y >= config.mapMinY && y <= config.mapMaxY;
}

function beginSpawnDrone(opts, modelArg) {
  const spotId = typeof opts === 'string' ? opts : opts?.spotId;
  const model = typeof opts === 'string' ? modelArg : opts?.model;
  let x, y, z;
  if (spotId) {
    console.log(`[spawnDrone] REQUEST: spotId=${spotId}, model=${model}`);
    const spot = mapSpots.find((s) => s.id === spotId);
    if (!spot) throw new Error(`Unknown map spot "${spotId}".`);
    ({ x, y, z } = spot);
  } else {
    x = Number(opts?.x); y = Number(opts?.y); z = Number(opts?.z);
    console.log(`[spawnDrone] REQUEST: x=${x}, y=${y}, z=${z}, model=${model}`);
    if (![x, y, z].every(Number.isFinite)) throw new Error('x, y, and z must be finite numbers.');
    if (!isInsideMapBounds(x, y)) throw new Error('Spawn point is outside the map bounds.');
  }

  if (!spawnableDroneModels.includes(model)) throw new Error(`Drone model "${model}" is not spawnable.`);

  const instance = nextDroneInstance++;
  const droneId = `${model}_${instance}`;
  console.log(`[spawnDrone] Assigned instance=${instance}, droneId=${droneId}`);

  if (drones.has(droneId)) throw new Error(`Drone ${droneId} already exists. Use a different model.`);

  const entry = {
    model,
    instance,
    droneId,
    // The model is created at this known position before PX4 starts. Keep a
    // visible map marker immediately, then replace this fallback with live
    // Gazebo pose queries as soon as the model appears in the running world.
    pose: null,
    gazeboSpawned: false,
    status: 'spawning',
    statusError: null,
    containerName: null,
    px4Ready: false,
    telemetryConnected: false,
    lastCommand: null,
    commandStatus: null,
    target: null,
    videoStatusPort: 6600 + instance,
    lastLine: null,
  };
  drones.set(droneId, entry);
  console.log(`[spawnDrone] Registered drone ${droneId} in memory, status=spawning`);
  broadcastDashboard();

  const operation = (async () => {
    try {
      const mapCenterX = (config.mapMinX + config.mapMaxX) / 2;
      const mapCenterY = (config.mapMinY + config.mapMaxY) / 2;
      const dx = mapCenterX - x;
      const dy = mapCenterY - y;
      const headingToCenter = (Math.atan2(dx, dy) * 180 / Math.PI + 360) % 360; // 0=N/+Y, 90=E/+X
      const yawRad = Math.atan2(dy, dx); // Gazebo ENU yaw, 0=+X
      console.log(`[spawnDrone] Creating Gazebo model ${droneId} at (${x},${y},${z}) facing map center (${mapCenterX.toFixed(2)},${mapCenterY.toFixed(2)}) heading=${headingToCenter.toFixed(1)}°`);
      await runGazeboSpawn(droneId, model, x, y, z, yawRad);
      entry.gazeboSpawned = true;
      entry.pose = { x, y, z, heading: headingToCenter, updatedAt: null };
      await refreshGazeboDroneCount();
      broadcastDashboard();
      console.log(`[spawnDrone] Map marker for ${droneId} initialized at Gazebo spawn pose (${x},${y},${z}); awaiting live pose updates`);
      console.log(`[spawnDrone] Starting PX4 container for ${droneId}`);
      const containerName = await startPx4Container(instance, model, x, y, z, droneId, yawRad);
      entry.containerName = containerName;
      console.log(`[spawnDrone] Container ${containerName} started for ${droneId}`);
      entry.status = 'starting';
      broadcastDashboard();

      const bridge = new PtyBridge(containerName, `${config.logDir}/px4_pty_${droneId}.log`);
      bridge.onLine((line) => {
        entry.lastLine = line;
        if (/ready for takeoff/i.test(line)) {
          entry.px4Ready = true;
          if (entry.status === 'starting') entry.status = 'ready';
        } else if (/PX4 did not reach.*ready for takeoff/i.test(line)) {
          entry.status = 'error';
          entry.statusError = line.trim();
        }
        broadcastDashboard();
      });
      ptyBridges.set(droneId, bridge);
      bridge.start();
      console.log(`[spawnDrone] PTY bridge started for ${droneId}, watching ${config.logDir}/px4_pty_${droneId}.log`);

      // ---------------------------------------------------------------------------
      // Establish MAVLink telemetry connection early so drone-master can send
      // commands (goto, etc.) as soon as PX4's MAVLink stream is up, without
      // waiting for the full "ready for takeoff" console message.
      // ---------------------------------------------------------------------------
      const telemetry = new Px4Telemetry({
        droneId,
        targetSystemId: instance + 1,
        commandPort: 18600 + instance * 10,
        receivePort: 14600 + instance * 10,
        host: '127.0.0.1',
      });
      telemetryClients.set(droneId, telemetry);
      telemetry.onPosition = (pos) => {
        const local = gpsToGazebo(pos.lat, pos.lon);
        entry.pose = {
          ...entry.pose,
          ...(local ? { x: local.x, y: local.y } : {}),
          lat: pos.lat,
          lon: pos.lon,
          alt: pos.alt,
          relativeAlt: pos.relativeAlt,
          heading: pos.hdg,
          updatedAt: new Date().toISOString(),
        };
      };
      telemetry.onTargetPosition = (target) => {
        if (!target) {
          entry.target = null;
          return;
        }
        const local = gpsToGazebo(target.lat, target.lon);
        if (!local) {
          entry.target = null;
          return;
        }
        entry.target = {
          x: local.x,
          y: local.y,
          lat: target.lat,
          lon: target.lon,
          alt: target.alt,
        };
      };
      telemetry.onConnect = () => {
        entry.telemetryConnected = true;
        if (entry.status === 'starting') entry.status = 'ready';
        console.log(`[spawnDrone] MAVLink telemetry connected for ${droneId}`);
        void uploadGeofenceForDrone(droneId, telemetry, x, y, z);
        broadcastDashboard();
      };
      telemetry.onLog = (msg) => console.log(msg);
      try {
        await telemetry.start();
      } catch (err) {
        console.error(`[spawnDrone] Failed to start MAVLink telemetry for ${droneId}: ${err.message}`);
      }

      // PX4_GZ_STANDALONE makes PX4 attach to the existing model. Keep the
      // spawn operation pending until Gazebo reports the entity and PX4 is ready.
      console.log(`[spawnDrone] Waiting for Gazebo pose and PX4 ready-for-takeoff for ${droneId}...`);
      const [pose] = await Promise.all([
        waitForDronePose(droneId, 180000),
        // Readiness is determined from the PTY output file written by the
        // drone entrypoint. The live tail bridge is only for streaming console
        // output and can miss a line if it attaches during file creation.
        waitForPx4Ready(containerName, droneId, 370000),
      ]);
      entry.pose = pose;
      entry.px4Ready = true;
      entry.status = 'ready';
      console.log(`[spawnDrone] Gazebo pose for ${droneId}: x=${entry.pose.x}, y=${entry.pose.y}, z=${entry.pose.z}`);
      broadcastDashboard();
    } catch (error) {
      if (entry.containerName) await stopAndRemoveContainer(entry.containerName);
      const bridge = ptyBridges.get(droneId);
      if (bridge) { bridge.stop(); ptyBridges.delete(droneId); }
      let gazeboModelRemoved = false;
      try {
        await runGazeboRemove(droneId);
        gazeboModelRemoved = true;
      } catch (cleanupError) {
        console.error(`[spawnDrone] Failed to remove Gazebo model ${droneId}: ${cleanupError.message}`);
      }
      if (gazeboModelRemoved) {
        entry.gazeboSpawned = false;
        entry.pose = null;
      }
      await refreshGazeboDroneCount();
      entry.status = 'error';
      entry.statusError = error.message;
      broadcastDashboard();
      console.error(`[spawnDrone] ERROR for ${droneId}: ${error.message}`);
      throw error;
    }
  })();

  droneOperations.set(droneId, operation);
  operation.finally(() => droneOperations.delete(droneId)).catch(() => {});

  return { droneId, instance, model, operation, entry };
}

async function spawnDrone(spotId, model) {
  const { operation } = beginSpawnDrone(spotId, model);
  return await operation;
}

async function deleteDrone(model, instance = 0, opts = {}) {
  const droneId = `${model}_${instance}`;
  const deregisterOnly = opts.deregisterOnly === true;
  console.log(`[deleteDrone] ${deregisterOnly ? 'Deregistering' : 'Deleting'} ${droneId}`);
  const entry = [...drones.values()].find((e) => e.droneId === droneId);
  if (!entry) {
    if (deregisterOnly) return { model, instance, alreadyGone: true };
    throw new Error(`Drone ${droneId} is not registered.`);
  }
  entry.status = 'stopping';
  broadcastDashboard();

  const bridge = ptyBridges.get(droneId);
  if (bridge) bridge.stop();
  ptyBridges.delete(droneId);

  const telemetry = telemetryClients.get(droneId);
  if (telemetry) {
    telemetry.stop();
    telemetryClients.delete(droneId);
  }

  if (!deregisterOnly) {
    if (entry.containerName) {
      console.log(`[deleteDrone] Stopping and removing container ${entry.containerName}`);
      await stopAndRemoveContainer(entry.containerName);
    }

    try {
      await runGazeboRemove(droneId);
    } catch (error) {
      console.error(`[deleteDrone] Failed to remove Gazebo model ${droneId}: ${error.message}`);
    }
  }

  drones.delete(droneId);
  latestPoses.delete(droneId);
  lastDronePositionLogAt.delete(droneId);
  await refreshGazeboDroneCount();
  broadcastDashboard();
  console.log(`[deleteDrone] ${droneId} ${deregisterOnly ? 'deregistered' : 'deleted'} successfully`);
  return { model, instance };
}

async function runGazeboRemove(model, entityType = 2) {
  return new Promise((resolve, reject) => {
    const request = `type: ${entityType}, name: ${JSON.stringify(model)}`;
    const cmd = `${GZ_ENV} && ${GZ_BIN} service -s ${shellQuote(`/world/${config.world}/remove`)} --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 --req ${shellQuote(request)}`;
    const child = spawn('bash', ['-lc', cmd], {
      stdio: ['ignore', 'pipe', 'pipe'],
      env: { ...process.env, GZ_PARTITION: process.env.GZ_PARTITION || 'oulu-simulation' },
    });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => {
      if (code !== 0) return reject(new Error(stderr.trim() || `Gazebo remove service exited with code ${code}`));
      if (!/data:\s*true/i.test(stdout)) {
        return reject(new Error(`Gazebo did not confirm removal of ${model}: ${stdout.trim() || stderr.trim() || 'empty response'}`));
      }
      latestPoses.delete(model);
      lastDronePositionLogAt.delete(model);
      resolve();
    });
  });
}

async function runGazeboSpawn(modelName, model, x, y, z, yawRad = 0) {
  const modelPath = path.join(config.px4Directory, 'Tools/simulation/gz/models', model, 'model.sdf');
  const halfYaw = yawRad / 2;
  const qz = Math.sin(halfYaw);
  const qw = Math.cos(halfYaw);
  const request = `sdf_filename: ${JSON.stringify(modelPath)}, name: ${JSON.stringify(modelName)}, pose: { position: { x: ${x} y: ${y} z: ${z} } orientation: { z: ${qz} w: ${qw} } }`;
  const cmd = `${GZ_ENV} && ${GZ_BIN} service -s ${shellQuote(`/world/${config.world}/create`)} --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 --req ${shellQuote(request)}`;
  return new Promise((resolve, reject) => {
    const child = spawn('bash', ['-lc', cmd], {
      stdio: ['ignore', 'pipe', 'pipe'],
      env: { ...process.env, GZ_PARTITION: process.env.GZ_PARTITION || 'oulu-simulation' },
    });
    let stdout = '';
    let stderr = '';
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', reject);
    child.once('close', (code) => {
      if (code !== 0) return reject(new Error(stderr.trim() || `Gazebo model creation exited with code ${code}`));
      if (!/data:\s*true/i.test(stdout)) {
        return reject(new Error(`Gazebo did not confirm model creation: ${stdout.trim() || stderr.trim() || 'empty response'}`));
      }
      console.log(`[runGazeboSpawn] Created ${modelName} from ${modelPath}`);
      resolve(stdout.trim());
    });
  });
}

async function runGazeboActorSpawn(actorId, x, y, z) {
  const baseActorSdfPath = '/opt/simulator/ros2_ws/install/share/gazebo_ros_actor_plugin/config/skins/DoctorFemaleWalk/model.sdf';
  const baseSdf = readFileSync(baseActorSdfPath, 'utf8');
  const pathTopic = `/actor/${actorId}/cmd_path`;
  const poseTopic = `/actor/${actorId}/pose`;
  const pluginXml = `
      <plugin filename="libgazebo_ros_actor_plugin.so" name="gazebo_ros_actor_plugin::GazeboRosActorCommand">
        <follow_mode>path</follow_mode>
        <vel_topic>/actor/${actorId}/cmd_vel</vel_topic>
        <path_topic>${pathTopic}</path_topic>
        <pose_topic>${poseTopic}</pose_topic>
        <linear_velocity>1.2</linear_velocity>
        <animation_factor>4.0</animation_factor>
        <linear_tolerance>0.1</linear_tolerance>
        <angular_tolerance>0.0872</angular_tolerance>
        <angular_velocity>2.5</angular_velocity>
        <default_rotation>1.57</default_rotation>
        <ground_follow>true</ground_follow>
        <ground_ray_height>50.0</ground_ray_height>
        <ground_ray_depth>100.0</ground_ray_depth>
        <ground_offset>0.0</ground_offset>
      </plugin>`;

  const spawnViaSdf = async (sdfContent, label) => {
    const tmpSdfPath = `/var/log/oulu-simulation/actor_spawn_${actorId}_${label}.sdf`;
    writeFileSync(tmpSdfPath, sdfContent, 'utf8');
    // Pose is embedded in the SDF. Do not also pass it in EntityFactory request:
    // for actors, Gazebo can apply both, causing doubled world position.
    const request = `sdf_filename: ${JSON.stringify(tmpSdfPath)}, name: ${JSON.stringify(actorId)}`;
    const cmd = `${GZ_ENV} && ${GZ_BIN} service -s ${shellQuote(`/world/${config.world}/create`)} --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 --req ${shellQuote(request)}`;
    return new Promise((resolve, reject) => {
      const child = spawn('bash', ['-lc', cmd], {
        stdio: ['ignore', 'pipe', 'pipe'],
        env: { ...process.env, GZ_PARTITION: process.env.GZ_PARTITION || 'oulu-simulation' },
      });
      let stdout = '';
      let stderr = '';
      child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
      child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
      child.once('error', reject);
      child.once('close', (code) => {
        if (code !== 0) return reject(new Error(stderr.trim() || `Gazebo actor creation exited with code ${code}. stdout=${stdout.trim()}`));
        if (!/data:\s*true/i.test(stdout)) {
          return reject(new Error(`Gazebo did not confirm actor creation: ${stdout.trim() || stderr.trim() || 'empty response'}`));
        }
        console.log(`[runGazeboActorSpawn] ${actorId} (${label}) create response: ${stdout.trim()}`);
        resolve({ stdout: stdout.trim(), tmpSdfPath });
      });
    });
  };

  let actorSdf = baseSdf.replace(/<actor\s+name="[^"]*"/, `<actor name="${actorId}"`);
  actorSdf = actorSdf.replace(/<pose>[^<]*<\/pose>/, `<pose>${x} ${y} ${z} 0 0 0</pose>`);
  if (!actorSdf.includes('</actor>')) {
    throw new Error(`Actor SDF missing </actor>: ${baseActorSdfPath}`);
  }
  const withPlugin = actorSdf.replace('</actor>', `${pluginXml}\n    </actor>`);
  const verify = async (label) => {
    try {
      const pose = await readDronePose(actorId);
      console.log(`[runGazeboActorSpawn] Verified ${actorId} (${label}) in Gazebo at (${pose.x.toFixed(2)}, ${pose.y.toFixed(2)}, ${pose.z.toFixed(2)})`);
      return true;
    } catch (error) {
      console.warn(`[runGazeboActorSpawn] Could not verify ${actorId} (${label}) via gz model --pose: ${error.message}`);
      return false;
    }
  };

  try {
    const result = await spawnViaSdf(withPlugin, 'plugin');
    console.log(`[runGazeboActorSpawn] Created ${actorId} with path plugin`);
    await verify('plugin');
    return result.stdout;
  } catch (error) {
    console.warn(`[runGazeboActorSpawn] Plugin spawn failed for ${actorId}, retrying without plugin: ${error.message}`);
    const result = await spawnViaSdf(actorSdf, 'plain');
    console.log(`[runGazeboActorSpawn] Created ${actorId} without path plugin`);
    await verify('plain');
    return result.stdout;
  }
}

async function publishActorPath(actorId, pathPoints) {
  const pathTopic = `/actor/${actorId}/cmd_path`;
  const poseParts = pathPoints.map((p) => {
    const x = Number(p.x);
    const y = Number(p.y);
    const z = Number(p.z ?? 0);
    return `pose { position { x: ${x} y: ${y} z: ${z} } orientation { x: 0 y: 0 z: 0 w: 1 } }`;
  }).join(' ');
  const msg = poseParts;
  const cmd = `${GZ_ENV} && timeout 10s ${GZ_BIN} topic -t ${shellQuote(pathTopic)} -m gz.msgs.Pose_V -p ${shellQuote(msg)}`;
  const stdout = await runDocker(['exec', config.gazeboContainerName, 'bash', '-lc', cmd]);
  console.log(`[publishActorPath] ${actorId} -> ${pathTopic} (${pathPoints.length} pts) ${stdout.trim()}`);
}

async function moveActorToPoint(actorId, targetX, targetY) {
  const entry = actors.get(actorId);
  if (!entry) throw new Error(`Actor ${actorId} is not registered.`);
  if (entry.status !== 'ready') throw new Error(`Actor ${actorId} is not ready (status=${entry.status}).`);
  if (!isInsideMapBounds(targetX, targetY)) throw new Error('Target point is outside the map bounds.');

  const goal = { x: Number(targetX), y: Number(targetY) };
  const gps = gazeboToGps(goal.x, goal.y);
  const body = { x: goal.x, y: goal.y, lat: gps?.lat, lon: gps?.lon };

  if (entry.walkerPort) {
    const res = await fetch(`http://127.0.0.1:${entry.walkerPort}/move`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(body),
      signal: AbortSignal.timeout(20000),
    });
    const result = await res.json().catch(() => ({}));
    if (!res.ok) throw new Error(result.error || `Walker move failed (${res.status})`);
    entry.target = result.target || goal;
    entry.path = Array.isArray(result.path) ? result.path : [];
    broadcastDashboard();
    return { actorId, target: entry.target, path: entry.path };
  }

  // Legacy fallback
  const start = { x: Number(entry.pose?.x ?? 0), y: Number(entry.pose?.y ?? 0) };
  const path = findActorPath(start, goal);
  if (path.length < 2) throw new Error('Could not compute a path for the actor.');
  entry.target = { x: goal.x, y: goal.y };
  entry.path = path;
  await publishActorPath(actorId, path);
  broadcastDashboard();
  return { actorId, target: entry.target, path };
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
    await sendPx4Command(entry.containerName, 'param save', entry.instance);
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
    const mapCenterX = (config.mapMinX + config.mapMaxX) / 2;
    const mapCenterY = (config.mapMinY + config.mapMaxY) / 2;
    const yawRad = Math.atan2(mapCenterY - y, mapCenterX - x);
    const containerName = await startPx4Container(entry.instance, model, x, y, z, droneId, yawRad);
    entry.containerName = containerName;
    entry.status = 'starting';
    entry.px4Ready = false;
    entry.telemetryConnected = false;
    entry.commandStatus = null;
    broadcastDashboard();

    const newBridge = new PtyBridge(containerName, `${config.logDir}/px4_pty_${entry.droneId}.log`);
    newBridge.onLine((line) => {
      entry.lastLine = line;
      if (/ready for takeoff/i.test(line)) {
        entry.px4Ready = true;
        if (entry.status === 'starting') entry.status = 'ready';
      }
      broadcastDashboard();
    });
    ptyBridges.set(entry.droneId, newBridge);
    newBridge.start();

    // ---------------------------------------------------------------------------
    // (Re)establish MAVLink telemetry connection early so commands can be sent
    // as soon as PX4's MAVLink stream is up.
    // ---------------------------------------------------------------------------
    const oldTelemetry = telemetryClients.get(entry.droneId);
    if (oldTelemetry) {
      oldTelemetry.stop();
      telemetryClients.delete(entry.droneId);
    }
    const rebootTelemetry = new Px4Telemetry({
      droneId: entry.droneId,
      targetSystemId: entry.instance + 1,
      commandPort: 18600 + entry.instance * 10,
      receivePort: 14600 + entry.instance * 10,
      host: '127.0.0.1',
    });
    telemetryClients.set(entry.droneId, rebootTelemetry);
    rebootTelemetry.onPosition = (pos) => {
      const local = gpsToGazebo(pos.lat, pos.lon);
      entry.pose = {
        ...entry.pose,
        ...(local ? { x: local.x, y: local.y } : {}),
        lat: pos.lat,
        lon: pos.lon,
        alt: pos.alt,
        relativeAlt: pos.relativeAlt,
        heading: pos.hdg,
        updatedAt: new Date().toISOString(),
      };
    };
    rebootTelemetry.onTargetPosition = (target) => {
      if (!target) {
        entry.target = null;
        return;
      }
      const local = gpsToGazebo(target.lat, target.lon);
      if (!local) {
        entry.target = null;
        return;
      }
      entry.target = {
        x: local.x,
        y: local.y,
        lat: target.lat,
        lon: target.lon,
        alt: target.alt,
      };
    };
    rebootTelemetry.onConnect = () => {
      entry.telemetryConnected = true;
      if (entry.status === 'starting') entry.status = 'ready';
      console.log(`[rebootDrone] MAVLink telemetry connected for ${entry.droneId}`);
      void uploadGeofenceForDrone(entry.droneId, rebootTelemetry, x, y, z);
      broadcastDashboard();
    };
    rebootTelemetry.onLog = (msg) => console.log(msg);
    try {
      await rebootTelemetry.start();
    } catch (err) {
      console.error(`[rebootDrone] Failed to start MAVLink telemetry for ${entry.droneId}: ${err.message}`);
    }

    const waitForTelemetryOrReady = async (id, timeoutMs) => {
      const deadline = Date.now() + timeoutMs;
      while (Date.now() < deadline) {
        if (drones.get(id)?.telemetryConnected) return;
        await new Promise((resolve) => setTimeout(resolve, 500));
      }
      throw new Error(`Timed out waiting for telemetry/ready for ${id}`);
    };
    const [pose] = await Promise.all([
      waitForDronePose(droneId, 180000),
      Promise.race([newBridge.waitForReady(370000), waitForTelemetryOrReady(droneId, 370000)]),
    ]);
    entry.pose = pose;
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
    await sendPx4Command(entry.containerName, `failure ${sensor} ${state}`, entry.instance);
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
 * Lists running PX4 containers and extracts their configured model and
 * instance. This is used for startup discovery and instance allocation;
 * it does not prove that the corresponding Gazebo entity exists.
 */
async function getGazeboDrones() {
  try {
    const containerNames = [];

    // Current naming for drone-master spawned containers
    try {
      const output = await runDocker(['ps', '--filter', 'name=simulator-drone-', '--format', '{{.Names}}']);
      output.split(/\r?\n/).filter(Boolean).map((name) => name.trim()).forEach((name) => {
        if (name.includes('drone-master')) return;
        containerNames.push(name);
      });
    } catch {
      // Ignore errors
    }

    // Legacy naming: oulu-* drone containers
    try {
      const output = await runDocker(['ps', '--filter', 'name=oulu-', '--format', '{{.Names}}']);
      output.split(/\r?\n/).filter(Boolean).map((name) => name.trim()).forEach((name) => {
        if (/^oulu-.*-drone-\d+$/.test(name) || name === 'oulu-px4') containerNames.push(name);
      });
    } catch {
      // Ignore errors
    }

    // Initial px4 container from docker-compose
    try {
      const output = await runDocker(['ps', '--filter', 'name=simulator-px4-1', '--format', '{{.Names}}']);
      if (output.trim()) containerNames.push('simulator-px4-1');
    } catch {
      // Ignore errors
    }

    const uniqueNames = [...new Set(containerNames)];
    const containerSignature = uniqueNames.slice().sort().join(',');
    const containerSetChanged = containerSignature !== lastLoggedPx4ContainerSignature;
    if (containerSetChanged) {
      lastLoggedPx4ContainerSignature = containerSignature;
      console.log(`[px4ContainerDiscovery] Running PX4 containers: ${uniqueNames.length}${uniqueNames.length ? ` (${uniqueNames.join(', ')})` : ''}`);
    }

    const dronesInGazebo = [];
    for (const name of uniqueNames) {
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

      // Try DRONE_MODEL env var (current spawned drone containers)
      if (!model) {
        try {
          const envOutput = await runDocker(['exec', name, 'sh', '-c', 'echo ${DRONE_MODEL:-}']);
          if (envOutput.trim()) {
            model = envOutput.trim();
          }
        } catch {
          // Ignore
        }
      }

      // Fall back to parsing container name
      if (!model) {
        if (name === 'simulator-px4-1') {
          model = 'x500_mono_cam';
        } else {
          let m = /^simulator-drone-(\d+)$/.exec(name);
          if (m) {
            // model unknown from name alone; try DRONE_INSTANCE only and skip if model unresolved
            instance = Number(m[1]);
          } else {
            m = /^oulu-([^_]+(?:_[^_]+)*)-drone-\d+$/.exec(name);
            if (m) model = m[1];
          }
        }
      }

      const nameMatch = /-(\d+)$/.exec(name);
      if (nameMatch) instance = Number(nameMatch[1]);

      if (model && spawnableDroneModels.includes(model)) {
        dronesInGazebo.push({ model, instance: Number.isFinite(instance) ? instance : 0, containerName: name });
        if (containerSetChanged) console.log(`[px4ContainerDiscovery] Identified ${model}_${Number.isFinite(instance) ? instance : 0} from ${name}`);
      }
    }

    if (containerSetChanged) console.log(`[px4ContainerDiscovery] Identified PX4 drone containers: ${dronesInGazebo.length}`);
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
    const droneEntries = [...drones.values()].filter((entry) => entry.status !== 'stopping').map((entry) => entry.droneId);
    await Promise.all(droneEntries.map(async (entityId) => {
      try {
        const pose = await readDronePose(entityId);
        latestPoses.set(entityId, pose);
        lastDronePoseQueryErrors.delete(entityId);
      } catch (error) {
        lastDronePoseQueryErrors.set(entityId, error.message);
      }
    }));
    await Promise.all([...actors.values()].filter((entry) => entry.status !== 'stopping').map(async (entry) => {
      try {
        if (entry.walkerPort) {
          let walkerState = null;
          try {
            const res = await fetch(`http://127.0.0.1:${entry.walkerPort}/state`, { signal: AbortSignal.timeout(2000) });
            if (res.ok) walkerState = await res.json();
          } catch (error) {
            lastDronePoseQueryErrors.set(entry.actorId, error.message);
          }

          if (walkerState) {
            if (walkerState.pose) { entry.pose = walkerState.pose; latestPoses.set(entry.actorId, walkerState.pose); }
            if (Array.isArray(walkerState.path)) entry.path = walkerState.path;
            if (walkerState.target !== undefined) entry.target = walkerState.target;
            if (['ready', 'spawning', 'starting', 'error'].includes(walkerState.status)) entry.status = walkerState.status;
            if (walkerState.statusError !== undefined) entry.statusError = walkerState.statusError;
            lastDronePoseQueryErrors.delete(entry.actorId);
          }

          // Walker may be slow/unreachable while the actor already exists in Gazebo.
          // Fall back to direct Gazebo pose so the UI can still show the actor.
          if (!entry.pose) {
            try {
              const pose = await readDronePose(entry.actorId);
              latestPoses.set(entry.actorId, pose);
              entry.pose = pose;
              lastDronePoseQueryErrors.delete(entry.actorId);
            } catch (error) {
              if (!walkerState) lastDronePoseQueryErrors.set(entry.actorId, error.message);
            }
          }
        } else {
          const pose = await readDronePose(entry.actorId);
          latestPoses.set(entry.actorId, pose);
          lastDronePoseQueryErrors.delete(entry.actorId);
        }
      } catch (error) {
        lastDronePoseQueryErrors.set(entry.actorId, error.message);
      }
    }));
    applyPushedPoses();
    const now = Date.now();
    logDronePositions(now);
    logActorPositions(now);
  } finally {
    dronePollRunning = false;
    broadcastDashboard();
  }
}

async function refreshGazeboDroneCount() {
  const models = new Set(spawnableDroneModels);
  const entities = new Set();
  for (const name of latestPoses.keys()) {
    const match = /^(.+)_(\d+)$/.exec(name);
    if (match && models.has(match[1])) entities.add(name);
  }
  for (const entry of drones.values()) {
    if (entry.gazeboSpawned) entities.add(entry.droneId);
  }
  gazeboDroneCountCache = entities.size;
  const entitySignature = [...entities].sort().join(',');
  if (entitySignature !== lastLoggedGazeboEntitySignature) {
    lastLoggedGazeboEntitySignature = entitySignature;
    console.log(`[gazeboEntityDiscovery] Gazebo drone entities known to drone-master: ${entities.size}${entities.size ? ` (${[...entities].join(', ')})` : ''}`);
  }
}

let droneContainerMonitorRunning = false;
async function reapStoppedDroneContainers() {
  if (droneContainerMonitorRunning) return;
  droneContainerMonitorRunning = true;
  try {
    for (const entry of drones.values()) {
      if (!entry.containerName || ['stopping', 'rebooting', 'error'].includes(entry.status)) continue;
      let containerState;
      try {
        containerState = JSON.parse(await runDocker([
          'inspect', '--format', '{{json .State}}', entry.containerName,
        ]));
      } catch (error) {
        if (!/No such container|No such object/i.test(error.message)) continue;
        containerState = null;
      }
      if (containerState?.Running) continue;
      const status = String(containerState?.Status || '').toLowerCase();
      if (containerState && ['created', 'starting', 'restarting', 'paused', 'removing'].includes(status)) continue;

      const exitCode = containerState?.ExitCode;
      const reason = containerState?.OOMKilled
        ? `PX4 container ${entry.containerName} was OOM-killed (exit ${exitCode})`
        : containerState
          ? `PX4 container ${entry.containerName} ${status || 'stopped'} (exit ${exitCode})${containerState.Error ? `: ${containerState.Error}` : ''}`
          : `PX4 container ${entry.containerName} disappeared`;
      entry.status = 'error';
      entry.statusError = reason;
      const bridge = ptyBridges.get(entry.droneId);
      if (bridge) { bridge.stop(); ptyBridges.delete(entry.droneId); }
      try {
        await runGazeboRemove(entry.droneId);
        entry.gazeboSpawned = false;
        entry.pose = null;
        console.warn(`[reapStoppedDroneContainers] Removed ${entry.droneId} after ${reason}`);
      } catch (error) {
        entry.statusError += `; Gazebo model cleanup failed: ${error.message}`;
        console.error(`[reapStoppedDroneContainers] Could not remove ${entry.droneId}: ${error.message}`);
      }
      await refreshGazeboDroneCount();
      broadcastDashboard();
    }
  } finally {
    droneContainerMonitorRunning = false;
  }
}

let actorContainerMonitorRunning = false;
async function reapStoppedActorContainers() {
  if (actorContainerMonitorRunning) return;
  actorContainerMonitorRunning = true;
  try {
    for (const entry of actors.values()) {
      if (!entry.walkerContainerName || ['stopping', 'error'].includes(entry.status)) continue;
      let containerState;
      try {
        containerState = JSON.parse(await runDocker([
          'inspect', '--format', '{{json .State}}', entry.walkerContainerName,
        ]));
      } catch (error) {
        if (!/No such container|No such object/i.test(error.message)) continue;
        containerState = null;
      }
      if (containerState?.Running) continue;
      const status = String(containerState?.Status || '').toLowerCase();
      if (containerState && ['created', 'starting', 'restarting', 'paused', 'removing'].includes(status)) continue;

      const exitCode = containerState?.ExitCode;
      const reason = containerState?.OOMKilled
        ? `Walker container ${entry.walkerContainerName} was OOM-killed (exit ${exitCode})`
        : containerState
          ? `Walker container ${entry.walkerContainerName} ${status || 'stopped'} (exit ${exitCode})${containerState.Error ? `: ${containerState.Error}` : ''}`
          : `Walker container ${entry.walkerContainerName} disappeared`;
      entry.status = 'error';
      entry.statusError = reason;
      entry.path = [];
      entry.target = null;
      try {
        await runGazeboRemove(entry.actorId, 8);
        entry.pose = null;
        console.warn(`[reapStoppedActorContainers] Removed ${entry.actorId} from Gazebo after ${reason}`);
      } catch (error) {
        entry.statusError += `; Gazebo actor cleanup failed: ${error.message}`;
        console.error(`[reapStoppedActorContainers] Could not remove ${entry.actorId}: ${error.message}`);
      }
      latestPoses.delete(entry.actorId);
      lastDronePositionLogAt.delete(entry.actorId);
      broadcastDashboard();
    }
  } finally {
    actorContainerMonitorRunning = false;
  }
}

const dronePollTimer = setInterval(() => { void pollDronePose(); }, config.dronePollMs);
const gazeboDroneCountTimer = setInterval(() => { void refreshGazeboDroneCount(); }, 5000);
const droneContainerMonitorTimer = setInterval(() => {
  void reapStoppedDroneContainers();
  void reapStoppedActorContainers();
}, 3000);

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
  const worldSelected = Boolean(selectedWorldPath);
  return {
    type: 'dashboard',
    availableWorlds,
    selectedWorldPath,
    selectedWorldName: worldSelected ? config.world : '',
    drones: droneControlSnapshot().drones,
    actors: actorControlSnapshot(),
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
    mapBounds: worldSelected ? {
      minX: config.mapMinX,
      minY: config.mapMinY,
      maxX: config.mapMaxX,
      maxY: config.mapMaxY,
      width: config.mapMaxX - config.mapMinX,
      height: config.mapMaxY - config.mapMinY,
    } : null,
    mapGeoref: worldSelected && worldHasGeographicTerrain ? {
      latitude: config.mapOriginLat,
      longitude: config.mapOriginLon,
      elevation: config.mapElevation,
      heading: config.mapHeading,
    } : null,
    mapFootprint: worldSelected ? (config.mapFootprint || null) : null,
    mapView: worldSelected ? {
      centerLat: config.mapCenterLat,
      centerLon: config.mapCenterLon,
      zoom: config.mapZoom,
      swLat: config.mapSwLat,
      swLon: config.mapSwLon,
      neLat: config.mapNeLat,
      neLon: config.mapNeLon,
    } : null,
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

const groundZCache = new Map(); // worldSdf -> { highestZ, source, at }

function resolveWorldSdf() {
  if (config.worldSdf && config.worldSdf.trim()) return config.worldSdf;
  if (selectedWorldPath) return path.join(config.assetsDir, selectedWorldPath);
  return '';
}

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
      const text = stdout.trim();
      try {
        resolve(JSON.parse(text));
      } catch {
        if (code === 0) reject(new Error(`Invalid JSON from ${path.basename(scriptPath)}: ${text.slice(0, 500)}`));
        else reject(new Error(stderr.trim() || text || `${path.basename(scriptPath)} exited with code ${code}`));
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

const handler = (req, res) => {
  const url = new URL(req.url || '/', 'http://localhost');

  if (url.pathname === '/api/maps' && req.method === 'GET') {
    sendJson(res, 200, { worlds: availableWorlds, selectedWorldPath, selectedWorldName: config.world });
    return;
  }

  if (url.pathname === '/api/maps/select' && req.method === 'POST') {
    void (async () => {
      try {
        let body = '';
        for await (const chunk of req) body += chunk;
        const payload = JSON.parse(body || '{}');
        const selected = availableWorlds.find((world) => world.path === payload.path);
        if (!selected) throw new Error('Choose a world with GPS coordinates and a valid terrain heightmap.');
        const sdfPath = path.resolve(config.assetsDir, selected.path);
        if (!sdfPath.startsWith(`${path.resolve(config.assetsDir)}${path.sep}`)) throw new Error('Invalid world path.');
        config.hasSelectedFootprint = false;
        config.mapFootprint = null;
        if (!configureMapFromWorld(sdfPath)) throw new Error('Could not load the selected world GPS and terrain bounds.');
        selectedWorldPath = selected.path;
        worldHasGeographicTerrain = true;
        mapSpots = createMapSpots();
        groundZCache.clear();

        // Reset drone/actor state tied to the previous Gazebo instance.
        for (const bridge of ptyBridges.values()) { try { bridge.stop(); } catch {} }
        ptyBridges.clear();
        for (const drone of drones.values()) {
          if (drone?.containerName) { try { await stopAndRemoveContainer(drone.containerName); } catch {} }
        }
        drones.clear();
        actors.clear();
        droneOperations.clear();
        latestPoses.clear();
        lastDronePositionLogAt.clear();
        lastDronePoseQueryErrors.clear();
        gazeboDroneCountCache = 0;
        lastLoggedGazeboEntitySignature = null;
        lastLoggedPx4ContainerSignature = null;

        const containerWorldSdf = `/opt/simulator/assets/${selected.path.split(path.sep).join('/')}`;
        const gazebo = await startGazeboForSelectedWorld(containerWorldSdf, config.world);
        broadcastDashboard();
        sendJson(res, 200, {
          selectedWorldPath,
          selectedWorldName: config.world,
          gazebo,
          message: `Gazebo started with world ${config.world}.`,
        });
      } catch (error) {
        console.error('[maps/select] Failed to select/start world:', error);
        sendJson(res, 400, { error: error.message });
      }
    })();
    return;
  }

  if (url.pathname === '/api/ground-z' && req.method === 'POST') {
    void (async () => {
      try {
        let body = '';
        for await (const chunk of req) body += chunk;
        const payload = JSON.parse(body || '{}');
        const x = Number(payload.x);
        const y = Number(payload.y);
        if (!Number.isFinite(x) || !Number.isFinite(y)) throw new Error('x and y must be finite numbers.');
        const worldSdf = resolveWorldSdf();
        if (!worldSdf) throw new Error('No world SDF is configured. Select a world first.');
        const result = await getGroundZAt(worldSdf, x, y);
        sendJson(res, 200, result);
      } catch (error) {
        sendJson(res, 400, { ok: false, error: error.message });
      }
    })();
    return;
  }

  // --- Drone spawning ---
  if (url.pathname === '/api/drones/spawn' && req.method === 'POST') {
    void (async () => {
      let body = '';
      for await (const chunk of req) body += chunk;
      const payload = JSON.parse(body || '{}');
      console.log(`[HTTP] POST /api/drones/spawn: spotId=${payload.spotId}, model=${payload.model}, x=${payload.x}, y=${payload.y}, z=${payload.z}`);
      try {
        const spawnOpts = (payload.x !== undefined || payload.y !== undefined || payload.z !== undefined)
          ? { x: payload.x, y: payload.y, z: payload.z, model: payload.model }
          : { spotId: payload.spotId, model: payload.model };
        const { droneId, instance, model, entry } = beginSpawnDrone(spawnOpts);
        sendJson(res, 202, {
          accepted: true,
          droneId,
          instance,
          model,
          status: entry.status,
          message: `Spawning ${model}…`,
          ...droneControlSnapshot(),
        });
      } catch (error) {
        console.error(`[HTTP] POST /api/drones/spawn: error: ${error.message}`);
        if (!res.headersSent) {
          sendJson(res, 500, { error: error.message, ...droneControlSnapshot() });
        }
      }
    })();
    return;
  }

  // --- Actor spawning ---
  if (url.pathname === '/api/map-click' && req.method === 'POST') {
    void (async () => {
      try {
        let body = '';
        for await (const chunk of req) body += chunk;
        const payload = JSON.parse(body || '{}');
        const lat = Number(payload.lat);
        const lon = Number(payload.lon);
        const x = Number(payload.x);
        const y = Number(payload.y);
        const latText = Number.isFinite(lat) ? lat.toFixed(7) : 'n/a';
        const lonText = Number.isFinite(lon) ? lon.toFixed(7) : 'n/a';
        const xText = Number.isFinite(x) ? x.toFixed(2) : 'n/a';
        const yText = Number.isFinite(y) ? y.toFixed(2) : 'n/a';
        console.log(`[mapClick] lat=${latText} lon=${lonText} gazebo=(${xText}, ${yText})`);
        sendJson(res, 200, { ok: true });
      } catch (error) {
        if (!res.headersSent) sendJson(res, 400, { error: error.message });
      }
    })();
    return;
  }

  if (url.pathname === '/api/actors/spawn' && req.method === 'POST') {
    void (async () => {
      let body = '';
      for await (const chunk of req) body += chunk;
      const payload = JSON.parse(body || '{}');
      try {
        const { actorId, entry } = beginSpawnActor(payload.x, payload.y, payload.z);
        sendJson(res, 202, {
          accepted: true,
          actorId,
          model: entry.model,
          status: entry.status,
          message: `Spawning ${entry.model}…`,
          actors: actorControlSnapshot(),
        });
      } catch (error) {
        console.error(`[HTTP] POST /api/actors/spawn: error: ${error.message}`);
        if (!res.headersSent) sendJson(res, 400, { error: error.message, actors: actorControlSnapshot() });
      }
    })();
    return;
  }

  // --- Actor movement ---
  const actorMoveReq = /^\/api\/actors\/([^/]+)\/move$/.exec(url.pathname);
  if (actorMoveReq && req.method === 'POST') {
    void (async () => {
      let body = '';
      for await (const chunk of req) body += chunk;
      const payload = JSON.parse(body || '{}');
      const actorId = decodeURIComponent(actorMoveReq[1]);
      const x = Number(payload.x);
      const y = Number(payload.y);
      try {
        const result = await moveActorToPoint(actorId, x, y);
        console.log(`[HTTP] POST /api/actors/${actorId}/move -> (${x}, ${y}), path=${result.path?.length || 0} points`);
        sendJson(res, 200, { ...result, actors: actorControlSnapshot() });
      } catch (error) {
        console.error(`[HTTP] POST /api/actors/${actorId}/move: ${error.message}`);
        if (!res.headersSent) sendJson(res, 400, { error: error.message, actors: actorControlSnapshot() });
      }
    })();
    return;
  }

  // --- Actor deletion ---
  const actorDeleteReq = /^\/api\/actors\/([^/]+)$/.exec(url.pathname);
  if (actorDeleteReq && req.method === 'DELETE') {
    const actorId = decodeURIComponent(actorDeleteReq[1]);
    const deregisterOnly = url.searchParams.get('source') === 'entrypoint';
    void deleteActor(actorId, { deregisterOnly })
      .then((result) => sendJson(res, 200, { ...result, actors: actorControlSnapshot() }))
      .catch((error) => sendJson(res, 500, { error: error.message, actors: actorControlSnapshot() }));
    return;
  }

  // --- Drone deletion ---
  const deleteReq = /^\/api\/drones\/([^/]+)\/(\d+)$/.exec(url.pathname);
  if (deleteReq && req.method === 'DELETE') {
    const model = decodeURIComponent(deleteReq[1]);
    const instance = Number(deleteReq[2]);
    const deregisterOnly = url.searchParams.get('source') === 'entrypoint';
    console.log(`[HTTP] DELETE /api/drones/${model}/${instance}${deregisterOnly ? ' (entrypoint deregister)' : ''}`);
    const operation = deleteDrone(model, instance, { deregisterOnly });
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
    const knownGazeboDrones = [...drones.values()]
      .filter((entry) => entry.gazeboSpawned)
      .map(({ model, instance, containerName }) => ({ model, instance, containerName }));
    sendJson(res, 200, {
      ...droneControlSnapshot(),
      actors: actorControlSnapshot(),
      gazeboDrones: Math.max(gazeboDroneCountCache, knownGazeboDrones.length),
      gazeboDroneList: knownGazeboDrones,
      activeOperations: droneOperations.size > 0,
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

  // --- Drone goto ---
  const gotoReq = /^\/api\/drones\/([^/]+)\/(\d+)\/goto$/.exec(url.pathname);
  if (gotoReq && req.method === 'POST') {
    const model = decodeURIComponent(gotoReq[1]);
    const instance = Number(gotoReq[2]);
    const droneId = `${model}_${instance}`;
    void (async () => {
      try {
        let body = '';
        for await (const chunk of req) body += chunk;
        const payload = JSON.parse(body || '{}');
        const entry = drones.get(droneId);
        if (!entry) throw new Error(`Unknown drone ${droneId}.`);
        const droneRelAlt = Number(entry.pose?.relativeAlt);
        const droneZAlt = Number(entry.pose?.z);
        const flying = (Number.isFinite(droneRelAlt) && droneRelAlt > 1.5) || (Number.isFinite(droneZAlt) && droneZAlt > 5 && !Number.isFinite(droneRelAlt));
        if (!flying) {
          throw new Error(`Drone ${droneId} is grounded. Take off before sending goto commands.`);
        }
        const telemetry = telemetryClients.get(droneId);
        if (!telemetry || !entry.telemetryConnected) {
          throw new Error(`Drone ${droneId} is not connected to drone-master telemetry yet.`);
        }

        let lat = Number(payload.lat);
        let lon = Number(payload.lon);
        const hasLatLon = Number.isFinite(lat) && Number.isFinite(lon);
        const x = Number(payload.x);
        const y = Number(payload.y);
        const hasXY = Number.isFinite(x) && Number.isFinite(y);
        if (hasXY) {
          const gps = gazeboToGps(x, y);
          if (!gps) throw new Error('Could not convert map coordinates to GPS for this world.');
          lat = gps.lat;
          lon = gps.lon;
        } else if (!hasLatLon) {
          throw new Error('x,y or lat,lon coordinates are required.');
        }

        const relAlt = Number.isFinite(Number(payload.alt))
          ? Number(payload.alt)
          : (Number.isFinite(entry.pose?.relativeAlt) ? Number(entry.pose.relativeAlt) : 30);
        telemetry.goto(lat, lon, relAlt);

        const local = hasXY ? { x, y } : gpsToGazebo(lat, lon);
        if (local) {
          entry.target = { x: local.x, y: local.y, lat, lon, alt: relAlt };
          broadcastDashboard();
        }
        sendJson(res, 200, { ok: true, droneId, target: entry.target, ...droneControlSnapshot() });
      } catch (error) {
        console.error(`[HTTP] POST /api/drones/${model}/${instance}/goto: error: ${error.message}`);
        sendJson(res, 400, { error: error.message, ...droneControlSnapshot() });
      }
    })();
    return;
  }

  // --- Drone takeoff ---
  const takeoffReq = /^\/api\/drones\/([^/]+)\/(\d+)\/takeoff$/.exec(url.pathname);
  if (takeoffReq && req.method === 'POST') {
    const model = decodeURIComponent(takeoffReq[1]);
    const instance = Number(takeoffReq[2]);
    const droneId = `${model}_${instance}`;
    console.log(`[HTTP] POST /api/drones/${model}/${instance}/takeoff`);
    void (async () => {
      try {
        const entry = drones.get(droneId);
        if (!entry) throw new Error(`Unknown drone ${droneId}.`);
        const telemetry = telemetryClients.get(droneId);
        entry.lastCommand = 'takeoff';
        entry.commandStatus = 'running';
        broadcastDashboard();
        if (telemetry && entry.telemetryConnected) {
          telemetry.takeoff(10);
        } else {
          if (!entry.containerName) throw new Error(`Drone ${droneId} has no PX4 container or telemetry connection.`);
          await sendPx4Command(entry.containerName, 'commander takeoff', entry.instance);
        }
        entry.commandStatus = 'ok';
        broadcastDashboard();
        sendJson(res, 200, { ok: true, droneId, ...droneControlSnapshot() });
      } catch (error) {
        const entry = drones.get(droneId);
        if (entry) entry.commandStatus = 'failed';
        broadcastDashboard();
        console.error(`[HTTP] POST /api/drones/${model}/${instance}/takeoff: error: ${error.message}`);
        sendJson(res, 400, { error: error.message, ...droneControlSnapshot() });
      }
    })();
    return;
  }

  // --- Drone land ---
  const landReq = /^\/api\/drones\/([^/]+)\/(\d+)\/land$/.exec(url.pathname);
  if (landReq && req.method === 'POST') {
    const model = decodeURIComponent(landReq[1]);
    const instance = Number(landReq[2]);
    const droneId = `${model}_${instance}`;
    console.log(`[HTTP] POST /api/drones/${model}/${instance}/land`);
    void (async () => {
      try {
        const entry = drones.get(droneId);
        if (!entry) throw new Error(`Unknown drone ${droneId}.`);
        const telemetry = telemetryClients.get(droneId);
        entry.lastCommand = 'land';
        entry.commandStatus = 'running';
        broadcastDashboard();
        if (telemetry && entry.telemetryConnected) {
          telemetry.land();
        } else {
          if (!entry.containerName) throw new Error(`Drone ${droneId} has no PX4 container or telemetry connection.`);
          await sendPx4Command(entry.containerName, 'commander land', entry.instance);
        }
        entry.commandStatus = 'ok';
        broadcastDashboard();
        sendJson(res, 200, { ok: true, droneId, ...droneControlSnapshot() });
      } catch (error) {
        const entry = drones.get(droneId);
        if (entry) entry.commandStatus = 'failed';
        broadcastDashboard();
        console.error(`[HTTP] POST /api/drones/${model}/${instance}/land: error: ${error.message}`);
        sendJson(res, 400, { error: error.message, ...droneControlSnapshot() });
      }
    })();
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
        actors: actorControlSnapshot(),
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
        actors: actorControlSnapshot(),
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
({ server, protocol } = await createWebServer({
  keyPath: config.sslKeyPath,
  certPath: config.sslCertPath,
  handler,
  name: 'drone-master',
}));
const wss = new WebSocketServer({ noServer: true });
const px4ConsoleWss = new WebSocketServer({ noServer: true });

wss.on('connection', (socket) => {
  users.add(socket);
  socket.send(JSON.stringify({ type: 'status', connected: true, world: config.world }));
  socket.send(JSON.stringify(dashboardMessage()));
  socket.on('close', () => users.delete(socket));
  socket.on('error', () => users.delete(socket));
});

px4ConsoleWss.on('connection', (socket, req) => {
  const url = new URL(req.url || '/', 'http://localhost');
  const m = /^\/ws\/px4\/(.+)$/.exec(url.pathname);
  const droneId = m ? decodeURIComponent(m[1]) : null;
  if (!droneId) {
    socket.close(1008, 'Missing drone id');
    return;
  }

  const send = (msg) => {
    if (socket.readyState === 1) socket.send(JSON.stringify(msg));
  };

  const entry = [...drones.values()].find((e) => e.droneId === droneId);
  send({ type: 'status', droneId, status: entry?.status || 'unknown', px4Ready: Boolean(entry?.px4Ready) });
  if (entry?.lastLine) send({ type: 'line', droneId, line: entry.lastLine });
  if (entry?.px4Ready || /ready for takeoff/i.test(entry?.lastLine || '')) {
    send({ type: 'ready', droneId, ready: true, line: entry?.lastLine || 'INFO  [commander] Ready for takeoff' });
  }

  const attach = () => {
    const bridge = ptyBridges.get(droneId);
    if (!bridge) return null;
    const listener = (line) => {
      send({ type: 'line', droneId, line });
      if (/ready for takeoff/i.test(line)) {
        send({ type: 'ready', droneId, ready: true, line });
      }
    };
    bridge.onLine(listener);
    return { bridge, listener };
  };

  let attached = attach();
  const poll = setInterval(() => {
    if (!attached) attached = attach();
    const e = [...drones.values()].find((d) => d.droneId === droneId);
    if (e && e.status === 'error') {
      send({ type: 'error', droneId, error: e.statusError || 'Drone error' });
    }
  }, 500);

  socket.on('close', () => clearInterval(poll));
  socket.on('error', () => clearInterval(poll));
});

server.on('upgrade', (request, socket, head) => {
  const url = new URL(request.url || '/', 'http://localhost');
  if (url.pathname.startsWith('/ws/px4/')) {
    px4ConsoleWss.handleUpgrade(request, socket, head, (ws) => {
      px4ConsoleWss.emit('connection', ws, request);
    });
    return;
  }
  wss.handleUpgrade(request, socket, head, (ws) => {
    wss.emit('connection', ws, request);
  });
});

// ---------------------------------------------------------------------------
// Startup
// ---------------------------------------------------------------------------

async function discoverExistingDrones() {
  const gazeboDrones = await getGazeboDrones();
  gazeboDroneCountCache = gazeboDrones.length;
  for (const { model, instance, containerName } of gazeboDrones) {
    const droneId = `${model}_${instance}`;
    if (drones.has(droneId)) continue;
    nextDroneInstance = Math.max(nextDroneInstance, instance + 1);
    drones.set(droneId, {
      model,
      instance,
      droneId,
      pose: null,
      gazeboSpawned: true,
      status: 'ready',
      statusError: null,
      containerName: containerName || null,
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

server.listen(config.port, '0.0.0.0', () => {
  console.log(`Drone master listening on ${protocol}://0.0.0.0:${config.port} (world: ${config.world})`);
});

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
  clearInterval(gazeboDroneCountTimer);
  clearInterval(droneContainerMonitorTimer);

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
  await new Promise((resolve) => px4ConsoleWss.close(resolve));
  if (server.listening) {
    await new Promise((resolve) => server.close(resolve));
  }
}

process.once('SIGINT', () => { void shutdown('SIGINT'); });
process.once('SIGTERM', () => { void shutdown('SIGTERM'); });
