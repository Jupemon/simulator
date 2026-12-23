#!/usr/bin/env node
import { existsSync, unlinkSync } from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

export function clearPlayerTracks(mapObjectsDir = process.env.MAP_OBJECTS_DIR || '/opt/simulator/map_objects') {
  const file = path.join(mapObjectsDir, 'player_trail.json');
  if (existsSync(file)) {
    unlinkSync(file);
    console.log(`[clear-player-tracks] removed ${file}`);
    return { removed: true, file };
  }
  console.log(`[clear-player-tracks] no player trail file at ${file}`);
  return { removed: false, file };
}

const isMain = process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) {
  clearPlayerTracks();
}

