#!/usr/bin/env node
import { readdirSync, existsSync, mkdirSync, writeFileSync, rmSync } from 'node:fs';
import path from 'node:path';

const revealedDir = process.env.REVEALED_MAP_DIR || '/opt/simulator/revealed_map';
const objectsDir = process.env.MAP_OBJECTS_DIR || '/opt/simulator/map_objects';

function clearDirJson(dir) {
  if (!existsSync(dir)) { mkdirSync(dir, { recursive: true }); return 0; }
  let n = 0;
  for (const name of readdirSync(dir)) {
    if (!name.toLowerCase().endsWith('.json')) continue;
    rmSync(path.join(dir, name), { force: true });
    n++;
  }
  return n;
}

mkdirSync(objectsDir, { recursive: true });
mkdirSync(revealedDir, { recursive: true });

// Clear revealed map files
const revealedCleared = clearDirJson(revealedDir);

// Clear placed map objects (NPCs / objects) by resetting known files
const npcFile = path.join(objectsDir, 'npcs.json');
writeFileSync(npcFile, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), npcs: [] }, null, 2));
const objectsFile = path.join(objectsDir, 'objects.json');
writeFileSync(objectsFile, JSON.stringify({ version: 1, updatedAt: new Date().toISOString(), objects: [] }, null, 2));

// Also remove other object json files that represent placed objects (if any), but keep non-json/system files.
let objectFilesCleared = 0;
for (const name of readdirSync(objectsDir)) {
  const full = path.join(objectsDir, name);
  if (!name.toLowerCase().endsWith('.json')) continue;
  if (name === 'npcs.json' || name === 'objects.json') continue;
  // player_trail.json is a trace; clear it too as part of map reset
  rmSync(full, { force: true });
  objectFilesCleared++;
}

console.log(JSON.stringify({ ok: true, revealedCleared, objectFilesCleared, npcsReset: true, objectsReset: true, revealedDir, objectsDir }));
