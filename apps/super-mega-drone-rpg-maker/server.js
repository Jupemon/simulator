import { createWebServer } from '../common/ssl.js';
import { readFileSync, readdirSync, existsSync, mkdirSync, writeFileSync, renameSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { randomUUID } from 'node:crypto';

const here = path.dirname(fileURLToPath(import.meta.url));
const config = {
  port: Number(process.env.PORT || 8092),
  assetsDir: process.env.SIMULATOR_ASSETS_PATH || '/opt/simulator/assets',
  mapObjectsDir: process.env.MAP_OBJECTS_DIR || path.resolve(here, '../../map_objects'),
  sslKeyPath: process.env.SSL_KEY_PATH || '',
  sslCertPath: process.env.SSL_CERT_PATH || '',
};

function readJson(file) { return JSON.parse(readFileSync(file, 'utf8')); }

function xmlValue(xml, tag) {
  const m = new RegExp(`<${tag}>([\\s\\S]*?)</${tag}>`, 'i').exec(xml || '');
  return m ? m[1].trim() : null;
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

function polygonFromSdf(xml) {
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
  const a = 6378137, f = 1 / 298.257223563, e2 = 2*f - f*f;
  const sinLat = Math.sin(latRad);
  const denom = Math.sqrt(1 - e2 * sinLat * sinLat);
  const primeVertical = a / denom;
  const meridional = a * (1 - e2) / (denom ** 3);
  const toGps = (x, y) => {
    const east = x * Math.cos(heading * Math.PI / 180) - y * Math.sin(heading * Math.PI / 180);
    const north = x * Math.sin(heading * Math.PI / 180) + y * Math.cos(heading * Math.PI / 180);
    return [lon + east / ((primeVertical + elev) * Math.cos(latRad)) * 180 / Math.PI,
            lat + north / (meridional + elev) * 180 / Math.PI];
  };
  const minX = -width / 2, maxX = width / 2, minY = -height / 2, maxY = height / 2;
  return { type: 'Polygon', coordinates: [[toGps(minX, minY), toGps(maxX, minY), toGps(maxX, maxY), toGps(minX, maxY), toGps(minX, minY)]] };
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
          const footprint = polygonFromFootprintFile(full) || polygonFromSdf(xml);
          if (!footprint) continue;
          const rel = path.relative(config.assetsDir, full).split(path.sep).join('/');
          worlds.push({ name: worldName, path: rel, footprint });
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

async function readJsonBody(req) {
  let body = '';
  for await (const chunk of req) body += chunk;
  return JSON.parse(body || '{}');
}

function contentType(filePath) {
  if (filePath.endsWith('.html')) return 'text/html; charset=utf-8';
  if (filePath.endsWith('.js')) return 'application/javascript; charset=utf-8';
  if (filePath.endsWith('.css')) return 'text/css; charset=utf-8';
  if (filePath.endsWith('.json')) return 'application/json; charset=utf-8';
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
  } catch { res.writeHead(404); res.end('Not found'); }
}

function npcsFile() { return path.join(config.mapObjectsDir, 'npcs.json'); }

function loadNpcs() {
  try {
    const data = readJson(npcsFile());
    const npcs = Array.isArray(data.npcs) ? data.npcs : [];
    return { version: 1, npcs: npcs.map(normalizeNpc).filter(Boolean) };
  } catch {
    return { version: 1, npcs: [] };
  }
}

function normalizeNpc(input) {
  if (!input || typeof input !== 'object') return null;
  const lat = Number(input.lat);
  const lon = Number(input.lon);
  if (!Number.isFinite(lat) || !Number.isFinite(lon) || Math.abs(lat) > 90 || Math.abs(lon) > 180) return null;
  const mode = input.mode === 'wander' ? 'wander' : 'stand';
  const wanderRadiusM = Math.max(5, Math.min(500, Number(input.wanderRadiusM) || 30));
  return {
    id: typeof input.id === 'string' && input.id ? input.id : `npc_${randomUUID().slice(0, 8)}`,
    name: String(input.name || 'NPC').slice(0, 60),
    lat, lon,
    mode,
    wanderRadiusM,
    icon: String(input.icon || 'person').slice(0, 40),
  };
}

function saveNpcs(data) {
  mkdirSync(config.mapObjectsDir, { recursive: true });
  const file = npcsFile();
  const tmp = file + '.tmp';
  writeFileSync(tmp, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), npcs: data.npcs }, null, 2));
  renameSync(tmp, file);
}

const { server, protocol } = await createWebServer({
  keyPath: config.sslKeyPath,
  certPath: config.sslCertPath,
  name: 'super-mega-drone-rpg-maker',
  handler: async (req, res) => {
    const url = new URL(req.url, `http://${req.headers.host || 'localhost'}`);
    if (req.method === 'GET' && url.pathname === '/api/world-footprints') {
      try { return sendJson(res, 200, { worlds: scanWorldFootprints() }); }
      catch (e) { return sendJson(res, 500, { error: e.message, worlds: [] }); }
    }
    if (req.method === 'GET' && url.pathname === '/api/map-objects/npcs') {
      return sendJson(res, 200, loadNpcs());
    }
    if (req.method === 'POST' && url.pathname === '/api/map-objects/npcs') {
      try {
        const payload = await readJsonBody(req);
        const npc = normalizeNpc(payload);
        if (!npc) return sendJson(res, 400, { error: 'Invalid NPC (lat/lon required)' });
        const data = loadNpcs();
        data.npcs.push(npc);
        saveNpcs(data);
        return sendJson(res, 200, { ok: true, npc, npcs: data.npcs });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'PUT' && url.pathname.startsWith('/api/map-objects/npcs/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const payload = await readJsonBody(req);
        const data = loadNpcs();
        const idx = data.npcs.findIndex(n => n.id === id);
        if (idx < 0) return sendJson(res, 404, { error: 'NPC not found' });
        const npc = normalizeNpc({ ...data.npcs[idx], ...payload, id });
        if (!npc) return sendJson(res, 400, { error: 'Invalid NPC' });
        data.npcs[idx] = npc;
        saveNpcs(data);
        return sendJson(res, 200, { ok: true, npc, npcs: data.npcs });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    if (req.method === 'DELETE' && url.pathname.startsWith('/api/map-objects/npcs/')) {
      try {
        const id = decodeURIComponent(url.pathname.split('/').pop() || '');
        const data = loadNpcs();
        const before = data.npcs.length;
        data.npcs = data.npcs.filter(n => n.id !== id);
        if (data.npcs.length === before) return sendJson(res, 404, { error: 'NPC not found' });
        saveNpcs(data);
        return sendJson(res, 200, { ok: true, npcs: data.npcs });
      } catch (e) { return sendJson(res, 500, { error: e.message }); }
    }
    return serveStatic(req, res);
  },
});

server.listen(config.port, () => {
  console.log(`[smdr-maker] Super Mega Drone RPG Maker listening on ${protocol} port ${config.port}`);
  console.log(`[smdr-maker] Assets dir: ${config.assetsDir}`);
  console.log(`[smdr-maker] Map objects dir: ${config.mapObjectsDir}`);
});
