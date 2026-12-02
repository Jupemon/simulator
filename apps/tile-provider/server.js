import http from 'node:http';
import https from 'node:https';
import crypto from 'node:crypto';
import fs from 'node:fs/promises';
import { createReadStream } from 'node:fs';
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';
import path from 'node:path';

const HERE = path.dirname(fileURLToPath(import.meta.url));
const PORT = Number(process.env.TILE_PROVIDER_PORT || 8082);
const HOST = '0.0.0.0';
const CACHE_DIR = process.env.TILE_CACHE_DIR || path.join(HERE, 'cache');
const CACHE_TTL_MS = Number(process.env.TILE_CACHE_TTL_MS || 7 * 24 * 60 * 60 * 1000);
const CACHE_MAX_AGE_S = Math.floor(CACHE_TTL_MS / 1000);
const UPSTREAM_TIMEOUT_MS = Number(process.env.TILE_UPSTREAM_TIMEOUT_MS || 15000);
const GZ_CMD = process.env.GZ_CMD || 'gz';
const GZ_WORLD = process.env.GZ_WORLD || 'Oulu_market_square';
const DRONE_DISCOVERY_MS = Number(process.env.DRONE_DISCOVERY_MS || 5000);
const BASE_ZOOM = Number(process.env.BASE_ZOOM || 15);

// Latest GPS position per navsat topic: { model, topic, lat, lon, alt, updatedAt }
const dronePositions = new Map();
const navsatSubscribers = new Map(); // topic -> { proc, buffer }
let droneDiscoveryTimer = null;

// Google tile servers. Requests are round-robined across them.
const GOOGLE_HOSTS = ['mt0.google.com', 'mt1.google.com', 'mt2.google.com', 'mt3.google.com'];
let nextGoogleHost = 0;

function nextGoogleHostName() {
  const name = GOOGLE_HOSTS[nextGoogleHost % GOOGLE_HOSTS.length];
  nextGoogleHost += 1;
  return name;
}

// QGroundControl requests tiles like:
//   /vt/lyrs=m&x={x}&y={y}&z={z}
//   /vt/lyrs=s&x={x}&y={y}&z={z}   (satellite)
// The pathname/search are forwarded to Google exactly as received.
function upstreamUrl(parsedUrl) {
  return `https://${nextGoogleHostName()}${parsedUrl.pathname}${parsedUrl.search}`;
}

function cacheFilePath(key) {
  return path.join(CACHE_DIR, `${key}.bin`);
}

function cacheMetaPath(key) {
  return path.join(CACHE_DIR, `${key}.json`);
}

// The cache key is the tile identity (path + query), not the upstream host:
// Google's mt0..mt3 hosts serve identical bytes for the same tile, so rotating
// the fetch host must not break cache hits for repeated QGroundControl requests.
function cacheKey(parsedUrl) {
  return crypto.createHash('sha1').update(`${parsedUrl.pathname}${parsedUrl.search}`).digest('hex');
}

function isCacheFresh(mtimeMs) {
  return Date.now() - mtimeMs <= CACHE_TTL_MS;
}

function sendJson(res, statusCode, payload) {
  const body = JSON.stringify(payload);
  res.writeHead(statusCode, {
    'content-type': 'application/json; charset=utf-8',
    'cache-control': 'no-store',
    'access-control-allow-origin': '*',
    'content-length': Buffer.byteLength(body),
  });
  res.end(body);
}

function fetchFromGoogle(url) {
  return new Promise((resolve, reject) => {
    const req = https.request(url, {
      method: 'GET',
      headers: {
        'User-Agent': 'Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/124.0 Safari/537.36',
        'Accept': 'image/png, image/webp, image/*;q=0.8, */*;q=0.5',
        'Referer': 'https://www.google.com/maps/',
        'Connection': 'close',
      },
    }, (response) => {
      const chunks = [];
      response.on('data', (chunk) => chunks.push(chunk));
      response.on('end', () => resolve({
        statusCode: response.statusCode ?? 0,
        headers: response.headers,
        body: Buffer.concat(chunks),
      }));
    });
    req.on('error', reject);
    req.setTimeout(UPSTREAM_TIMEOUT_MS, () => {
      req.destroy(new Error(`upstream request timed out after ${UPSTREAM_TIMEOUT_MS} ms`));
    });
    req.end();
  });
}

const pendingTileRequests = new Set();
// Tiles that have been provided to QGC (discovered), keyed by "z/x/y"
const discoveredTiles = new Set();

function tileKey(coords) {
  return `${coords.z}/${coords.x}/${coords.y}`;
}

function isDroneInTile(coords) {
  if (!coords) return false;
  const drones = [...dronePositions.values()];
  if (drones.length === 0) return false;
  const bounds = tileLatLonBounds(coords.z, coords.x, coords.y);
  for (const drone of drones) {
    if (drone.lat >= bounds.south && drone.lat <= bounds.north && drone.lon >= bounds.west && drone.lon <= bounds.east) {
      return { drone, bounds };
    }
  }
  return false;
}

function discoveredSiblingCount(coords) {
  const bx = coords.x - (coords.x & 1);
  const by = coords.y - (coords.y & 1);
  let count = 0;
  for (let dx = 0; dx <= 1; dx += 1) {
    for (let dy = 0; dy <= 1; dy += 1) {
      if (discoveredTiles.has(`${coords.z}/${bx + dx}/${by + dy}`)) count += 1;
    }
  }
  return count;
}

function canResolveTile(coords) {
  if (!coords) return null;
  const hit = isDroneInTile(coords);
  if (hit) return { reason: 'drone', drone: hit.drone };
  // If at least 2 of the 4 sibling tiles in the parent quad are discovered,
  // the remaining siblings can be provided instantly on request.
  const siblingCount = discoveredSiblingCount(coords);
  if (siblingCount >= 2) return { reason: 'siblings', siblingCount };
  return null;
}

function markTileDiscovered(coords) {
  if (!coords) return;
  const key = tileKey(coords);
  if (discoveredTiles.has(key)) return;
  discoveredTiles.add(key);
  console.log(`Tile discovered: ${key} (total discovered: ${discoveredTiles.size})`);
}

async function serveResolvedTile(req, res, parsedUrl, coords) {
  const url = upstreamUrl(parsedUrl);
  const key = cacheKey(parsedUrl);
  const file = cacheFilePath(key);
  let contentType = 'image/png';

  // Cache hit: serve the tile straight from disk.
  try {
    const stat = await fs.stat(file);
    if (isCacheFresh(stat.mtimeMs)) {
      try {
        const meta = JSON.parse(await fs.readFile(cacheMetaPath(key), 'utf8'));
        if (meta.contentType) contentType = meta.contentType;
      } catch {}
      if (!res.writableEnded) {
        res.writeHead(200, {
          'content-type': contentType,
          'cache-control': `public, max-age=${CACHE_MAX_AGE_S}`,
          'access-control-allow-origin': '*',
          'x-tile-provider': 'HIT',
        });
        console.log(`Tile cache HIT: ${url}`);
        createReadStream(file).pipe(res);
        markTileDiscovered(coords);
        flushPendingTileRequests();
      }
      return;
    }
  } catch {}

  // Fetch from Google.
  console.log(`Tile cache MISS: ${url}`);
  let upstreamResponse;
  try {
    upstreamResponse = await fetchFromGoogle(url);
  } catch (error) {
    console.error(`Tile proxy failed for ${url}: ${error.message}`);
    if (!res.writableEnded) sendJson(res, 502, { error: 'Failed to fetch map tile from provider.', detail: error.message });
    return;
  }

  const { statusCode, headers, body } = upstreamResponse;
  contentType = headers['content-type'] || 'image/png';

  if (statusCode !== 200 || !body || body.length === 0) {
    if (!res.writableEnded) {
      res.writeHead(statusCode || 502, {
        'content-type': 'text/plain; charset=utf-8',
        'access-control-allow-origin': '*',
      });
      res.end(body ? body.toString('utf8') : 'Upstream returned no content.');
    }
    return;
  }

  void (async () => {
    try {
      await fs.mkdir(CACHE_DIR, { recursive: true });
      await fs.writeFile(file, body);
      await fs.writeFile(cacheMetaPath(key), JSON.stringify({
        contentType,
        url,
        fetchedAt: new Date().toISOString(),
      }));
    } catch (error) {
      console.warn(`Could not cache tile ${url}: ${error.message}`);
    }
  })();

  if (!res.writableEnded) {
    res.writeHead(200, {
      'content-type': contentType,
      'cache-control': `public, max-age=${CACHE_MAX_AGE_S}`,
      'access-control-allow-origin': '*',
      'x-tile-provider': 'MISS',
      'content-length': body.length,
    });
    res.end(body);
    markTileDiscovered(coords);
    flushPendingTileRequests();
  }
}

function flushPendingTileRequests() {
  for (const pending of [...pendingTileRequests]) {
    if (pending.res.writableEnded || pending.res.destroyed) {
      pendingTileRequests.delete(pending);
      continue;
    }
    const resolution = canResolveTile(pending.coords);
    if (!resolution) continue;
    pendingTileRequests.delete(pending);
    if (resolution.reason === 'drone') {
      console.log(`Resolving tile (drone ${resolution.drone.model} at ${resolution.drone.lat.toFixed(7)},${resolution.drone.lon.toFixed(7)}): z=${pending.coords.z} x=${pending.coords.x} y=${pending.coords.y}`);
    } else {
      console.log(`Resolving tile (sibling quad ${resolution.siblingCount}/4 discovered): z=${pending.coords.z} x=${pending.coords.x} y=${pending.coords.y}`);
    }
    void serveResolvedTile(pending.req, pending.res, pending.parsedUrl, pending.coords).catch((error) => {
      console.error(`Deferred tile serve failed: ${error.message}`);
      if (!pending.res.headersSent) {
        try { sendJson(pending.res, 500, { error: 'Internal server error.', detail: error.message }); } catch {}
      }
    });
  }
}

async function serveTile(req, res, parsedUrl) {
  const coords = tileCoords(parsedUrl);
  const resolution = canResolveTile(coords);
  if (resolution && coords) {
    if (resolution.reason === 'drone') {
      console.log(`Tile immediately visible (drone ${resolution.drone.model} at ${resolution.drone.lat.toFixed(7)},${resolution.drone.lon.toFixed(7)}): z=${coords.z} x=${coords.x} y=${coords.y}`);
    } else {
      console.log(`Tile immediately visible (sibling quad ${resolution.siblingCount}/4 discovered): z=${coords.z} x=${coords.x} y=${coords.y}`);
    }
    await serveResolvedTile(req, res, parsedUrl, coords);
    return;
  }

  // No black tiles: hold request until drone position covers this tile
  // or sibling-quad discovery rule makes it available.
  if (coords) {
    console.log(`Holding tile request until discoverable: z=${coords.z} x=${coords.x} y=${coords.y} (tracked drones: ${dronePositions.size}, discovered: ${discoveredTiles.size})`);
  } else {
    console.log(`Holding tile request (no tile coords parsed): ${parsedUrl.pathname}${parsedUrl.search}`);
  }
  const pending = { req, res, parsedUrl, coords };
  pendingTileRequests.add(pending);
  const cleanup = () => { pendingTileRequests.delete(pending); };
  req.on('close', cleanup);
  res.on('close', cleanup);
}



function tileLatLonBounds(z, x, y) {
  const n = Math.pow(2, z);
  const west = (x / n) * 360 - 180;
  const east = ((x + 1) / n) * 360 - 180;
  const north = Math.atan(Math.sinh(Math.PI * (1 - (2 * y) / n))) * (180 / Math.PI);
  const south = Math.atan(Math.sinh(Math.PI * (1 - (2 * (y + 1)) / n))) * (180 / Math.PI);
  return { west, east, south, north };
}

function runCommand(command, args, timeoutMs = 5000) {
  return new Promise((resolve, reject) => {
    const child = spawn(command, args, { stdio: ['ignore', 'pipe', 'pipe'] });
    let stdout = '';
    let stderr = '';
    const timer = setTimeout(() => {
      child.kill('SIGKILL');
      reject(new Error(`${command} ${args.join(' ')} timed out after ${timeoutMs}ms`));
    }, timeoutMs);
    child.stdout.setEncoding('utf8').on('data', (chunk) => { stdout += chunk; });
    child.stderr.setEncoding('utf8').on('data', (chunk) => { stderr += chunk; });
    child.once('error', (error) => { clearTimeout(timer); reject(error); });
    child.once('close', (code) => {
      clearTimeout(timer);
      if (code === 0) resolve(stdout);
      else reject(new Error(stderr.trim() || `${command} exited with code ${code}`));
    });
  });
}

function modelFromNavsatTopic(topic) {
  const match = /^\/world\/[^/]+\/model\/([^/]+)\/link\/base_link\/sensor\/navsat_sensor\/navsat$/.exec(topic);
  return match ? match[1] : topic;
}

function parseNavsatMessage(text) {
  const latMatch = /latitude_deg:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)/.exec(text);
  const lonMatch = /longitude_deg:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)/.exec(text);
  const altMatch = /altitude:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)/.exec(text);
  if (!latMatch || !lonMatch) return null;
  const lat = Number(latMatch[1]);
  const lon = Number(lonMatch[1]);
  if (!Number.isFinite(lat) || !Number.isFinite(lon)) return null;
  const alt = altMatch ? Number(altMatch[1]) : null;
  return { lat, lon, alt: Number.isFinite(alt) ? alt : null };
}

function ensureNavsatSubscriber(topic) {
  if (navsatSubscribers.has(topic)) return;
  const model = modelFromNavsatTopic(topic);
  console.log(`Starting navsat subscriber for ${model}: ${topic}`);
  const proc = spawn(GZ_CMD, ['topic', '-e', '-t', topic], { stdio: ['ignore', 'pipe', 'pipe'] });
  const state = { proc, buffer: '' };
  navsatSubscribers.set(topic, state);
  proc.stdout.setEncoding('utf8').on('data', (chunk) => {
    state.buffer += chunk;
    const parts = state.buffer.split(/\n\s*\n/);
    state.buffer = parts.pop() || '';
    for (const part of parts) {
      const parsed = parseNavsatMessage(part);
      if (!parsed) continue;
      dronePositions.set(topic, { model, topic, lat: parsed.lat, lon: parsed.lon, alt: parsed.alt, updatedAt: Date.now() });
      flushPendingTileRequests();
    }
  });
  proc.stderr.setEncoding('utf8').on('data', (chunk) => {
    const msg = chunk.trim();
    if (msg) console.warn(`gz navsat stderr (${model}): ${msg}`);
  });
  proc.once('error', (error) => {
    console.warn(`Failed to start navsat subscriber for ${topic}: ${error.message}`);
    navsatSubscribers.delete(topic);
    dronePositions.delete(topic);
  });
  proc.once('close', (code, signal) => {
    console.warn(`Navsat subscriber stopped for ${model} (code ${code}, signal ${signal})`);
    navsatSubscribers.delete(topic);
    dronePositions.delete(topic);
  });
}

async function discoverDroneNavsatTopics() {
  try {
    const output = await runCommand(GZ_CMD, ['topic', '-l'], 5000);
    const topics = output.split(/\r?\n/).map((line) => line.trim()).filter(Boolean);
    const navsatTopics = topics.filter((topic) => /^\/world\/[^/]+\/model\/[^/]+\/link\/base_link\/sensor\/navsat_sensor\/navsat$/.test(topic));
    const wanted = new Set(navsatTopics);
    for (const topic of navsatTopics) ensureNavsatSubscriber(topic);
    for (const [topic, state] of navsatSubscribers.entries()) {
      if (!wanted.has(topic)) {
        console.log(`Stopping navsat subscriber for removed topic: ${topic}`);
        try { state.proc.kill('SIGTERM'); } catch {}
        navsatSubscribers.delete(topic);
        dronePositions.delete(topic);
      }
    }
    flushPendingTileRequests();
  } catch (error) {
    console.warn(`Could not discover navsat topics: ${error.message}`);
  }
}

function startDroneTracking() {
  void discoverDroneNavsatTopics();
  if (droneDiscoveryTimer === null) {
    droneDiscoveryTimer = setInterval(() => { void discoverDroneNavsatTopics(); }, DRONE_DISCOVERY_MS);
  }
}

function stopDroneTracking() {
  if (droneDiscoveryTimer) clearInterval(droneDiscoveryTimer);
  droneDiscoveryTimer = null;
  for (const [topic, state] of navsatSubscribers.entries()) {
    try { state.proc.kill('SIGTERM'); } catch {}
    navsatSubscribers.delete(topic);
  }
  dronePositions.clear();
}

function tileCoords(parsedUrl) {
  const pathMatch = /^\/(\d+)\/(\d+)\/(\d+)(?:\.[^/]*)?$/.exec(parsedUrl.pathname);
  if (pathMatch) {
    return { z: Number(pathMatch[1]), x: Number(pathMatch[2]), y: Number(pathMatch[3]) };
  }
  const source = `${parsedUrl.pathname}${parsedUrl.search}`;
  const values = {};
  for (const part of source.split(/[?&]/)) {
    const eq = part.split('=');
    if (eq.length >= 2) values[eq[0]] = eq.slice(1).join('=');
  }
  const z = Number(values.z);
  const x = Number(values.x);
  const y = Number(values.y);
  if (Number.isFinite(z) && Number.isFinite(x) && Number.isFinite(y)) {
    return { z, x, y };
  }
  return null;
}



const handler = (req, res) => {
  const parsedUrl = new URL(req.url || '/', 'http://localhost');
  console.log(`[${new Date().toISOString()}] ${req.method} ${req.url} from ${req.socket.remoteAddress}`);

  if (parsedUrl.pathname === '/health') {
    sendJson(res, 200, {
      ok: true,
      service: 'tile-provider',
      port: PORT,
      cacheDir: CACHE_DIR,
      cacheTtlSeconds: CACHE_MAX_AGE_S,
      world: GZ_WORLD,
      baseZoom: BASE_ZOOM,
      trackedDrones: dronePositions.size,
      pendingTileRequests: pendingTileRequests.size,
      discoveredTiles: discoveredTiles.size,
      drones: [...dronePositions.values()],
    });
    return;
  }

  if (parsedUrl.pathname === '/favicon.ico') {
    res.writeHead(204);
    res.end();
    return;
  }

  if (parsedUrl.pathname === '/' || parsedUrl.pathname === '') {
    const html = [
      '<!DOCTYPE html>',
      '<html lang="en">',
      '<head><meta charset="utf-8"><title>tile-provider</title></head>',
      '<body style="font-family: system-ui, sans-serif; padding: 2rem;">',
      '<h1>tile-provider</h1>',
      '<p>Middleware map tile proxy between QGroundControl and the Google Maps tile service.</p>',
      '<p>QGroundControl sends tile requests here instead of to Google directly, e.g.:</p>',
      '<pre style="background: #f5f5f5; padding: 0.5rem;">GET /vt/lyrs=m&amp;x={x}&amp;y={y}&amp;z={z}</pre>',
      '<p>Tiles are fetched from Google, cached on disk, and returned to QGroundControl.</p>',
      '<p><a href="/health">/health</a></p>',
      '</body>',
      '</html>',
    ].join('\n');
    res.writeHead(200, { 'content-type': 'text/html; charset=utf-8', 'cache-control': 'no-store' });
    res.end(html);
    return;
  }

  void serveTile(req, res, parsedUrl).catch((error) => {
    console.error(`Tile request failed: ${error.message}`);
    if (!res.headersSent) {
      sendJson(res, 500, { error: 'Internal server error.', detail: error.message });
    }
  });
};

let shuttingDown = false;
const server = http.createServer(handler);

server.listen(PORT, HOST, () => {
  console.log(`tile-provider listening on http://${HOST}:${PORT} (cache: ${CACHE_DIR}, ttl: ${CACHE_MAX_AGE_S}s, world: ${GZ_WORLD}, base zoom: ${BASE_ZOOM}, hold-until-covered mode)`);
  startDroneTracking();
});

async function shutdown(signal) {
  if (shuttingDown) return;
  shuttingDown = true;
  console.log(`\nReceived ${signal}; shutting down tile-provider...`);
  stopDroneTracking();
  if (server.listening) {
    await new Promise((resolve) => server.close(resolve));
  }
  console.log('tile-provider stopped.');
}

process.once('SIGINT', () => { void shutdown('SIGINT'); });
process.once('SIGTERM', () => { void shutdown('SIGTERM'); });
