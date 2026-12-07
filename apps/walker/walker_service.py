#!/usr/bin/env python3
import json
import math
import os
import shlex
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse
from urllib.request import urlopen, Request
from urllib.error import URLError, HTTPError

ACTOR_ID = os.environ.get('WALKER_ACTOR_ID', os.environ.get('DRONE_NAME', 'walker_0'))
WORLD = os.environ.get('GZ_WORLD', 'Oulu_market_square')
GZ_PARTITION = os.environ.get('GZ_PARTITION', 'oulu-simulation')
PORT = int(os.environ.get('WALKER_PORT', '8090'))
GZ_BIN = os.environ.get('GZ_BIN', 'gz')
LOG_DIR = os.environ.get('LOG_DIR', '/var/log/oulu-simulation')
SPAWN_X = float(os.environ.get('WALKER_SPAWN_X', '0'))
SPAWN_Y = float(os.environ.get('WALKER_SPAWN_Y', '0'))
# Default slightly above ground so the walker doesn't spawn clipped into uneven terrain.
SPAWN_Z = float(os.environ.get('WALKER_SPAWN_Z', '1.5'))
MODEL = os.environ.get('WALKER_MODEL', 'DoctorFemaleWalk')
OSRM_URL = os.environ.get('OSRM_URL', 'https://router.project-osrm.org')

# Map/georef for lat/lon <-> gazebo conversion
MAP_ORIGIN_LAT = float(os.environ.get('MAP_ORIGIN_LAT', 'nan'))
MAP_ORIGIN_LON = float(os.environ.get('MAP_ORIGIN_LON', 'nan'))
MAP_ELEVATION = float(os.environ.get('MAP_ELEVATION', '0'))
MAP_HEADING = float(os.environ.get('MAP_HEADING', '0'))
MAP_MIN_X = float(os.environ.get('MAP_MIN_X', '-1000'))
MAP_MAX_X = float(os.environ.get('MAP_MAX_X', '1000'))
MAP_MIN_Y = float(os.environ.get('MAP_MIN_Y', '-1000'))
MAP_MAX_Y = float(os.environ.get('MAP_MAX_Y', '1000'))

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3

state_lock = threading.Lock()
state = {
    'actorId': ACTOR_ID,
    'model': MODEL,
    'status': 'starting',
    'statusError': None,
    'pose': None,
    'target': None,
    'path': [],
    'waypoint': None,  # {lat, lon, x, y}
}


def log(msg):
    print(f'[{ACTOR_ID}] {msg}', flush=True)


def gz_env_cmd(cmd):
    return f'source /opt/ros/jazzy/setup.bash 2>/dev/null; source /opt/simulator/ros2_ws/install/setup.bash 2>/dev/null; source /opt/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh 2>/dev/null; export GZ_PARTITION={GZ_PARTITION}; {cmd}'


def run_cmd(cmd, timeout=15):
    return subprocess.run(['bash', '-lc', gz_env_cmd(cmd)], capture_output=True, text=True, timeout=timeout)


def _georef_ready():
    return math.isfinite(MAP_ORIGIN_LAT) and math.isfinite(MAP_ORIGIN_LON)


def _radii():
    lat_rad = math.radians(MAP_ORIGIN_LAT)
    sin_lat = math.sin(lat_rad)
    d = math.sqrt(1 - WGS84_E2 * sin_lat * sin_lat)
    n = WGS84_A / d
    m = WGS84_A * (1 - WGS84_E2) / (d ** 3)
    return lat_rad, n, m


def gazebo_to_gps(x, y):
    if not _georef_ready():
        return None
    lat_rad, n, m = _radii()
    east = x * math.cos(MAP_HEADING) - y * math.sin(MAP_HEADING)
    north = x * math.sin(MAP_HEADING) + y * math.cos(MAP_HEADING)
    lat = MAP_ORIGIN_LAT + north / (m + MAP_ELEVATION) * 180 / math.pi
    lon = MAP_ORIGIN_LON + east / ((n + MAP_ELEVATION) * math.cos(lat_rad)) * 180 / math.pi
    return {'lat': lat, 'lon': lon}


def gps_to_gazebo(lat, lon):
    if not _georef_ready():
        return None
    lat_rad, n, m = _radii()
    north = (lat - MAP_ORIGIN_LAT) * (m + MAP_ELEVATION) * math.pi / 180
    east = (lon - MAP_ORIGIN_LON) * ((n + MAP_ELEVATION) * math.cos(lat_rad)) * math.pi / 180
    x = east * math.cos(MAP_HEADING) + north * math.sin(MAP_HEADING)
    y = -east * math.sin(MAP_HEADING) + north * math.cos(MAP_HEADING)
    return {'x': x, 'y': y}


def inside_bounds(x, y):
    return MAP_MIN_X <= x <= MAP_MAX_X and MAP_MIN_Y <= y <= MAP_MAX_Y


def spawn_actor():
    skin = os.getenv('WALKER_SKIN', 'DoctorFemaleWalkArticulated')
    base_sdf_path = f'/opt/simulator/ros2_ws/install/share/gazebo_ros_actor_plugin/config/skins/{skin}/model.sdf'
    with open(base_sdf_path, 'r', encoding='utf-8') as f:
        base_sdf = f.read()

    model_sdf = base_sdf.replace('<model name="walker">', f'<model name="{ACTOR_ID}">', 1)
    model_sdf = model_sdf.replace('<pose>0 0 0 0 0 0</pose>', f'<pose>{SPAWN_X} {SPAWN_Y} {SPAWN_Z} 0 0 0</pose>', 1)

    plugin_xml = f'''
    <plugin filename="libgazebo_ros_actor_plugin.so" name="gazebo_ros_actor_plugin::GazeboRosActorCommand">
      <follow_mode>path</follow_mode>
      <vel_topic>/actor/{ACTOR_ID}/cmd_vel</vel_topic>
      <path_topic>/actor/{ACTOR_ID}/cmd_path</path_topic>
      <pose_topic>/actor/{ACTOR_ID}/pose</pose_topic>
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
      <max_ground_step>0.15</max_ground_step>
      <ground_ray_entity>collision_link</ground_ray_entity>
    </plugin>'''
    if '</model>' not in model_sdf:
        raise RuntimeError('Walker model SDF missing </model>')
    model_sdf = model_sdf.replace('</model>', plugin_xml + '\n  </model>', 1)

    os.makedirs(LOG_DIR, exist_ok=True)
    sdf_path = os.path.join(LOG_DIR, f'walker_spawn_{ACTOR_ID}.sdf')
    with open(sdf_path, 'w', encoding='utf-8') as f:
        f.write(model_sdf)

    req = f'sdf_filename: "{sdf_path}", name: "{ACTOR_ID}"'
    cmd = f'{GZ_BIN} service -s /world/{WORLD}/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 10000 --req ' + shlex.quote(req)
    proc = run_cmd(cmd, timeout=20)
    if proc.returncode != 0:
        raise RuntimeError(proc.stderr.strip() or proc.stdout.strip() or f'gz create failed ({proc.returncode})')
    if 'data: true' not in proc.stdout.lower():
        raise RuntimeError(f'gz create not confirmed: {proc.stdout.strip()} {proc.stderr.strip()}')
    log(f'spawned walker model in Gazebo at ({SPAWN_X}, {SPAWN_Y}, {SPAWN_Z})')


last_pose_read_error = None


def read_pose():
    global last_pose_read_error
    topic = f'/actor/{ACTOR_ID}/pose'
    cmd = f'timeout 2s {GZ_BIN} topic -t {shlex.quote(topic)} -m gz.msgs.Pose -e -n 1'
    proc = run_cmd(cmd, timeout=5)
    out = proc.stdout
    if not out:
        err = (proc.stderr or '').strip()
        last_pose_read_error = err or f'no output (exit {proc.returncode})'
        return None
    last_pose_read_error = None
    def num(label):
        import re
        m = re.search(label + r'\s*:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)', out)
        return float(m.group(1)) if m else None
    x = num(r'\bx')
    y = num(r'\by')
    z = num(r'\bz')
    if x is None or y is None:
        snippet = ' '.join(out.strip().split())[:200]
        last_pose_read_error = f'unparseable pose output: {snippet}'
        return None
    if z is None:
        z = 0.0
    import re
    ow = re.search(r'orientation[\s\S]*?\bw\s*:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)', out)
    ox = re.search(r'orientation[\s\S]*?\bx\s*:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)', out)
    oy = re.search(r'orientation[\s\S]*?\by\s*:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)', out)
    oz = re.search(r'orientation[\s\S]*?\bz\s*:\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)', out)
    yaw = 0.0
    if ow and ox and oy and oz:
        qw, qx, qy, qz = float(ow.group(1)), float(ox.group(1)), float(oy.group(1)), float(oz.group(1))
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)
    heading = (90 - math.degrees(yaw) + 360) % 360
    gps = gazebo_to_gps(x, y)
    return {
        'x': x, 'y': y, 'z': z,
        'heading': heading,
        'lat': gps['lat'] if gps else None,
        'lon': gps['lon'] if gps else None,
        'updatedAt': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
    }


def publish_path(points):
    topic = f'/actor/{ACTOR_ID}/cmd_path'
    parts = []
    for p in points:
        x = float(p['x'])
        y = float(p['y'])
        z = float(p.get('z', 0))
        parts.append(f'pose {{ position {{ x: {x} y: {y} z: {z} }} orientation {{ x: 0 y: 0 z: 0 w: 1 }} }}')
    msg = ' '.join(parts)
    cmd = f'timeout 10s {GZ_BIN} topic -t {shlex.quote(topic)} -m gz.msgs.Pose_V -p {shlex.quote(msg)}'
    proc = run_cmd(cmd, timeout=15)
    if proc.returncode != 0:
        raise RuntimeError(proc.stderr.strip() or proc.stdout.strip() or f'gz topic publish failed ({proc.returncode})')
    log(f'published path ({len(points)} pts) to {topic}')


def route_via_osrm(start_lat, start_lon, goal_lat, goal_lon):
    url = f'{OSRM_URL}/route/v1/foot/{start_lon},{start_lat};{goal_lon},{goal_lat}?overview=full&geometries=geojson'
    req = Request(url, headers={'User-Agent': 'oulu-walker/1.0'})
    with urlopen(req, timeout=10) as resp:
        data = json.loads(resp.read().decode('utf-8'))
    if data.get('code') != 'Ok' or not data.get('routes'):
        raise RuntimeError(f'OSRM error: {data.get("code")}')
    coords = data['routes'][0]['geometry']['coordinates']
    points = []
    for lon, lat in coords:
        g = gps_to_gazebo(lat, lon)
        if not g:
            continue
        x = max(MAP_MIN_X, min(MAP_MAX_X, g['x']))
        y = max(MAP_MIN_Y, min(MAP_MAX_Y, g['y']))
        points.append({'x': round(x, 3), 'y': round(y, 3), 'z': 0.0})
    # dedupe consecutive
    deduped = []
    for p in points:
        if not deduped or abs(deduped[-1]['x'] - p['x']) > 0.05 or abs(deduped[-1]['y'] - p['y']) > 0.05:
            deduped.append(p)
    return deduped


def compute_path(start, goal_x, goal_y, goal_lat=None, goal_lon=None):
    # start: {x,y,lat,lon}
    if goal_lat is None or goal_lon is None:
        g = gazebo_to_gps(goal_x, goal_y)
        if g:
            goal_lat, goal_lon = g['lat'], g['lon']
    if start.get('lat') is not None and start.get('lon') is not None and goal_lat is not None and goal_lon is not None:
        try:
            pts = route_via_osrm(start['lat'], start['lon'], goal_lat, goal_lon)
            if len(pts) >= 2:
                pts[0] = {'x': round(start['x'], 3), 'y': round(start['y'], 3), 'z': 0.0}
                pts[-1] = {'x': round(goal_x, 3), 'y': round(goal_y, 3), 'z': 0.0}
                return pts, 'osrm'
        except Exception as e:
            log(f'OSRM routing failed, falling back to straight line: {e}')
    return [
        {'x': round(start['x'], 3), 'y': round(start['y'], 3), 'z': 0.0},
        {'x': round(goal_x, 3), 'y': round(goal_y, 3), 'z': 0.0},
    ], 'straight'


def handle_move(payload):
    goal_x = payload.get('x')
    goal_y = payload.get('y')
    goal_lat = payload.get('lat')
    goal_lon = payload.get('lon')
    if goal_x is None and goal_y is None and goal_lat is not None and goal_lon is not None:
        g = gps_to_gazebo(float(goal_lat), float(goal_lon))
        if not g:
            raise RuntimeError('No georef available to convert lat/lon to gazebo')
        goal_x, goal_y = g['x'], g['y']
    if goal_x is None or goal_y is None:
        raise RuntimeError('Missing target x,y')
    goal_x = float(goal_x)
    goal_y = float(goal_y)
    if goal_lat is not None: goal_lat = float(goal_lat)
    if goal_lon is not None: goal_lon = float(goal_lon)
    if not inside_bounds(goal_x, goal_y):
        raise RuntimeError('Target outside map bounds')

    with state_lock:
        pose = state.get('pose')
        status = state.get('status')
    if status != 'ready':
        raise RuntimeError(f'Actor not ready (status={status})')
    if not pose:
        raise RuntimeError('Actor pose not yet available')
    start = {'x': pose['x'], 'y': pose['y'], 'lat': pose.get('lat'), 'lon': pose.get('lon')}
    path, source = compute_path(start, goal_x, goal_y, goal_lat, goal_lon)
    if len(path) < 2:
        raise RuntimeError('Could not compute path')
    publish_path(path)
    gps = gazebo_to_gps(goal_x, goal_y)
    target = {
        'x': round(goal_x, 3), 'y': round(goal_y, 3),
        'lat': goal_lat if goal_lat is not None else (gps['lat'] if gps else None),
        'lon': goal_lon if goal_lon is not None else (gps['lon'] if gps else None),
    }
    with state_lock:
        state['path'] = path
        state['target'] = target
        state['waypoint'] = target
        state['routeSource'] = source
    log(f'move to ({goal_x:.2f},{goal_y:.2f}) via {source}, {len(path)} pts')
    return {'ok': True, 'actorId': ACTOR_ID, 'target': target, 'path': path, 'routeSource': source}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, obj):
        body = json.dumps(obj).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ('/health', '/state'):
            with state_lock:
                snap = json.loads(json.dumps(state))
            return self._send(200, snap)
        return self._send(404, {'error': 'not found'})

    def do_POST(self):
        parsed = urlparse(self.path)
        length = int(self.headers.get('Content-Length', '0') or '0')
        raw = self.rfile.read(length) if length > 0 else b'{}'
        try:
            payload = json.loads(raw.decode('utf-8') or '{}')
        except Exception:
            return self._send(400, {'error': 'invalid json'})
        if parsed.path == '/move':
            try:
                result = handle_move(payload)
                return self._send(200, result)
            except Exception as e:
                log(f'move error: {e}')
                return self._send(400, {'error': str(e)})
        return self._send(404, {'error': 'not found'})


def pose_loop():
    last_pose_log = 0.0
    last_wait_log = 0.0
    ever_seen_pose = False
    while True:
        try:
            pose = read_pose()
            now = time.time()
            if pose:
                reached_target = None
                with state_lock:
                    state['pose'] = pose
                    was_status = state['status']
                    if state['status'] in ('starting', 'spawning', 'error'):
                        if state['status'] == 'error':
                            log(f'pose received while status=error ({state.get("statusError")}); marking actor ready')
                        state['status'] = 'ready'
                        state['statusError'] = None
                    target = state.get('target')
                    if target and state.get('status') == 'ready':
                        dx = pose['x'] - float(target.get('x', pose['x']))
                        dy = pose['y'] - float(target.get('y', pose['y']))
                        if dx * dx + dy * dy <= 0.5 * 0.5:
                            reached_target = target
                            state['target'] = None
                            state['waypoint'] = None
                            state['path'] = []
                if reached_target is not None:
                    log(f'reached target ({reached_target.get("x")}, {reached_target.get("y")}); cleared waypoint/path')
                if not ever_seen_pose:
                    log(f'first pose received: x={pose["x"]:.2f} y={pose["y"]:.2f} z={pose["z"]:.2f} heading={pose["heading"]:.1f}')
                    ever_seen_pose = True
                    last_pose_log = now
                elif now - last_pose_log >= 30:
                    log(f'pose ok: x={pose["x"]:.2f} y={pose["y"]:.2f} z={pose["z"]:.2f} status={state.get("status")}')
                    last_pose_log = now
            else:
                if not ever_seen_pose and now - last_wait_log >= 10:
                    with state_lock:
                        st = state.get('status')
                    err = last_pose_read_error
                    err_text = f', last_error={err}' if err else ''
                    log(f'waiting for actor pose on /actor/{ACTOR_ID}/pose (GZ_PARTITION={GZ_PARTITION}, status={st}{err_text})')
                    last_wait_log = now
        except Exception as e:
            log(f'pose poll error: {e}')
        time.sleep(1.0)


def main():
    with state_lock:
        state['status'] = 'spawning'
    try:
        spawn_actor()
        with state_lock:
            state['status'] = 'starting'
    except Exception as e:
        log(f'spawn failed: {e}')
        with state_lock:
            state['status'] = 'error'
            state['statusError'] = str(e)

    t = threading.Thread(target=pose_loop, daemon=True)
    t.start()

    server = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    log(f'walker service listening on 0.0.0.0:{PORT}')
    server.serve_forever()


if __name__ == '__main__':
    main()
