#!/usr/bin/env python

from flask import Flask, request, jsonify, send_from_directory, send_file, Response
import http.client
import itertools
import json
import mimetypes
import os
import re
import shutil
import socket
import tempfile
import threading
import io
import zipfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import quote
import requests
from utils.dem_tiles_downloader import download_dem_data
from utils.building_downloader import download_streetmap_data
from utils.utils import Utils
from utils.gazebo_world_generator import GazeboTerrainGenerator
from utils.maptile_utils import MapTileUtils
from utils.height_map_generator import HeightmapGenerator
from utils.param import GlobalParam

app = Flask(__name__)
lock = threading.Lock()

task_status = {"status": "idle", "messages": []} # Global variable to track task status
google_tile_hosts = itertools.cycle(('mt0.google.com', 'mt1.google.com', 'mt2.google.com', 'mt3.google.com'))
google_tile_hosts_lock = threading.Lock()
def get_map_dir(map_name):
	return os.path.join(GlobalParam.OUTPUT_BASE_PATH, map_name)


def write_world_footprint(map_dir, map_name, polygon_vertices):
	"""Persist the selected geographic area beside the generated world."""
	ring = []
	for vertex in polygon_vertices:
		if not isinstance(vertex, (list, tuple)) or len(vertex) < 2:
			raise ValueError('The selected footprint contains an invalid coordinate.')
		longitude, latitude = float(vertex[0]), float(vertex[1])
		if not (-180 <= longitude <= 180 and -90 <= latitude <= 90):
			raise ValueError('The selected footprint contains an out-of-range GPS coordinate.')
		ring.append([longitude, latitude])
	if len(ring) < 3:
		raise ValueError('The selected footprint must have at least three vertices.')
	if ring[0] != ring[-1]:
		ring.append(ring[0])
	west, south, east, north = MapTileUtils.bounds_from_polygon(ring)
	footprint = {
		'type': 'Feature',
		'properties': {'world_name': map_name, 'source': 'gazebo_terrain_generator'},
		'geometry': {'type': 'Polygon', 'coordinates': [ring]},
		'bbox': [west, south, east, north],
	}
	with open(os.path.join(map_dir, 'world_footprint.geojson'), 'w') as f:
		json.dump(footprint, f, indent=2)



def compute_auto_heightmap_size(bounds, dem_resolution):
	"""Return the nearest valid 2^n+1 heightmap size to the natural DEM tile dimensions."""
	dem_tiles = MapTileUtils.get_max_tilenumber(bounds, dem_resolution)
	x_count = dem_tiles['northeast'][0] - dem_tiles['northwest'][0] + 1
	y_count = dem_tiles['southwest'][1] - dem_tiles['northwest'][1] + 1
	natural_max = max(x_count * 512, y_count * 512)
	return HeightmapGenerator.get_nearest_map_size(natural_max)


@app.route('/google-tiles/<int:zoom>/<int:x>/<int:y>')
def google_satellite_tile(zoom, x, y):
	"""Fetch Google satellite imagery server-side so the browser uses same-origin tiles."""
	with google_tile_hosts_lock:
		host = next(google_tile_hosts)
	url = f'https://{host}/vt?lyrs=s&x={x}&y={y}&z={zoom}&s='
	try:
		upstream = requests.get(url, headers={
			'User-Agent': 'Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 Chrome/124.0 Safari/537.36',
			'Referer': 'https://www.google.com/maps/',
		}, timeout=(5, 20))
	except requests.RequestException as exc:
		app.logger.warning('Google tile request failed for %s/%s/%s: %s', zoom, x, y, exc)
		return jsonify({'error': 'Google tile request failed'}), 502

	response = Response(
		upstream.content,
		status=upstream.status_code,
		content_type=upstream.headers.get('Content-Type', 'image/jpeg'),
	)
	if upstream.ok:
		response.headers['Cache-Control'] = 'public, max-age=43200'
	return response


def valid_world_name(value):
	name = str(value or '').strip()
	if not name or name in ('.', '..') or Path(name).name != name or '/' in name or '\\' in name or '\x00' in name:
		return None
	return name


def install_world_in_assets(map_name, map_dir):
	assets_root = Path(os.environ.get('SIMULATOR_ASSETS_PATH', '/simulator-assets')).resolve()
	if not assets_root.is_dir():
		raise RuntimeError('Simulator assets folder is not mounted in the terrain generator container.')
	world_file = Path(map_dir) / f'{map_name}.world'
	if not world_file.is_file():
		raise FileNotFoundError('Generated world file not found.')

	target = assets_root / map_name
	if not target.resolve().is_relative_to(assets_root):
		raise ValueError('Invalid world name.')
	temporary = Path(tempfile.mkdtemp(prefix='.terrain-world-', dir=assets_root))
	try:
		shutil.copytree(
			map_dir,
			temporary,
			dirs_exist_ok=True,
			ignore=shutil.ignore_patterns('tiles', 'dem', 'building_tiles', 'metadata.json', 'buildings.geojson', '*.zip'),
		)
		if target.exists():
			if target.is_symlink() or not target.is_dir():
				raise ValueError('The destination for this world is not a directory.')
			shutil.rmtree(target)
		os.replace(temporary, target)
	finally:
		if temporary.exists():
			shutil.rmtree(temporary, ignore_errors=True)
	return target


def read_georeferenced_world(world_file):
	"""Return the SDF world name and origin GPS coordinates, or None if absent/invalid."""
	try:
		root = ET.parse(world_file).getroot()
		world = root if root.tag.rsplit('}', 1)[-1] == 'world' else next(
			(element for element in root.iter() if element.tag.rsplit('}', 1)[-1] == 'world'), None
		)
		if world is None:
			return None
		spherical = next(
			(element for element in world if element.tag.rsplit('}', 1)[-1] == 'spherical_coordinates'), None
		)
		if spherical is None:
			return None
		coordinates = {}
		for element in spherical:
			coordinates[element.tag.rsplit('}', 1)[-1]] = element.text
		latitude = float(coordinates.get('latitude_deg', 'nan'))
		longitude = float(coordinates.get('longitude_deg', 'nan'))
		if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
			return None
		return {'worldName': world.attrib.get('name') or world_file.stem, 'latitude': latitude, 'longitude': longitude}
	except (OSError, ET.ParseError, ValueError, TypeError):
		return None


def get_asset_world_path(world_path):
	"""Resolve an assets-relative world file, rejecting traversal and non-GPS worlds."""
	assets_root = Path(os.environ.get('SIMULATOR_ASSETS_PATH', '/simulator-assets')).resolve()
	if not assets_root.is_dir() or not isinstance(world_path, str) or not world_path or '\\' in world_path:
		return None
	asset_relative = Path(world_path)
	if asset_relative.is_absolute() or any(part in ('', '.', '..') for part in asset_relative.parts):
		return None
	try:
		world_file = (assets_root / asset_relative).resolve(strict=True)
		if not world_file.is_relative_to(assets_root) or not world_file.is_file() or world_file.suffix.lower() not in ('.world', '.sdf'):
			return None
		details = read_georeferenced_world(world_file)
		if details is None:
			return None
		return world_file, details
	except (OSError, RuntimeError, ValueError):
		return None


@app.route('/available-worlds', methods=['GET'])
def available_worlds():
	assets_root = Path(os.environ.get('SIMULATOR_ASSETS_PATH', '/simulator-assets')).resolve()
	if not assets_root.is_dir():
		return jsonify({'code': 200, 'worlds': []})

	worlds = []
	for world_file in sorted(assets_root.rglob('*'), key=lambda item: str(item).lower()):
		if not world_file.is_file() or world_file.suffix.lower() not in ('.world', '.sdf'):
			continue
		try:
			relative_path = world_file.resolve(strict=True).relative_to(assets_root)
		except (OSError, RuntimeError, ValueError):
			continue
		details = read_georeferenced_world(world_file)
		if details is None:
			continue
		worlds.append({
			'path': relative_path.as_posix(),
			'worldName': details['worldName'],
			'latitude': details['latitude'],
			'longitude': details['longitude'],
		})
	return jsonify({'code': 200, 'worlds': worlds})


def save_world_archive_in_assets(map_name, archive_bytes):
	assets_root = Path(os.environ.get('SIMULATOR_ASSETS_PATH', '/simulator-assets')).resolve()
	if not assets_root.is_dir():
		raise RuntimeError('Simulator assets folder is not mounted in the terrain generator container.')

	target = assets_root / f'{map_name}.zip'
	if not target.resolve().is_relative_to(assets_root):
		raise ValueError('Invalid archive name.')
	temporary = None
	try:
		with tempfile.NamedTemporaryFile(prefix='.terrain-archive-', suffix='.zip', dir=assets_root, delete=False) as archive:
			temporary = Path(archive.name)
			archive.write(archive_bytes)
		os.replace(temporary, target)
	finally:
		if temporary is not None and temporary.exists():
			temporary.unlink()
	return target


class DockerUnixConnection(http.client.HTTPConnection):
	def __init__(self, socket_path, timeout=20):
		super().__init__('localhost', timeout=timeout)
		self.socket_path = socket_path

	def connect(self):
		self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
		self.sock.settimeout(self.timeout)
		self.sock.connect(self.socket_path)


def docker_api_request(method, path, payload=None, expected=(200, 201, 204)):
	socket_path = os.environ.get('DOCKER_SOCKET_PATH', '/var/run/docker.sock')
	if not os.path.exists(socket_path):
		raise RuntimeError('Docker socket is not mounted in the terrain generator container.')
	connection = DockerUnixConnection(socket_path)
	try:
		connection.request('GET', '/version')
		version_response = connection.getresponse()
		version_body = version_response.read()
		if version_response.status != 200:
			raise RuntimeError(f'Docker API version lookup failed ({version_response.status}): {version_body.decode("utf-8", errors="replace")}')
		api_version = json.loads(version_body.decode('utf-8'))['ApiVersion']
		versioned_path = f'/v{api_version}{path}'
		body = json.dumps(payload).encode('utf-8') if payload is not None else None
		headers = {'Content-Type': 'application/json'} if body is not None else {}
		connection.request(method, versioned_path, body=body, headers=headers)
		response = connection.getresponse()
		response_body = response.read()
		if response.status not in expected:
			try:
				detail = json.loads(response_body.decode('utf-8')).get('message', response_body.decode('utf-8'))
			except (ValueError, AttributeError):
				detail = response_body.decode('utf-8', errors='replace')
			raise RuntimeError(f'Docker API returned {response.status}: {detail}')
		return json.loads(response_body.decode('utf-8')) if response_body else {}
	finally:
		connection.close()


def process_end_download(map_name, bounds, zoom_level, dem_resolution, include_buildings, polygon_vertices, api_key, heightmap_z_resolution, gazebo_version, target_heightmap_size, include_helipad, helipad_height):
	global task_status

	def progress(msg):
		task_status["messages"].append(msg)
		print(msg)

	try:
		task_status["status"] = "in_progress"
		map_dir = get_map_dir(map_name)

		mesh_dir = os.path.join(map_dir, 'mesh')
		if os.path.isdir(mesh_dir):
			shutil.rmtree(mesh_dir)

		# Write resolved target_heightmap_size to metadata for traceability
		metadata_path = os.path.join(map_dir, 'metadata.json')
		with open(metadata_path) as f:
			meta = json.load(f)
		meta['target_heightmap_size'] = target_heightmap_size
		with open(metadata_path, 'w') as f:
			json.dump(meta, f, indent=2)

		true_boundaries = MapTileUtils.get_true_boundaries(bounds, zoom_level)

		progress("Downloading elevation data (DEM)...")
		dem_path = os.path.join(map_dir, 'dem')
		download_dem_data(true_boundaries, dem_path, dem_resolution, api_key)

		if include_buildings:
			progress("Downloading building footprint data...")
			download_streetmap_data(true_boundaries, os.path.join(map_dir, 'building_tiles'), map_dir, api_key=api_key, polygon_vertices=polygon_vertices)

		terrain_generator = GazeboTerrainGenerator(map_dir, include_buildings, heightmap_z_resolution, gazebo_version, target_heightmap_size, include_helipad=include_helipad, helipad_height=helipad_height)
		terrain_generator.generate_gazebo_world(progress_cb=progress)
		write_world_footprint(map_dir, map_name, polygon_vertices)

		for cleanup_dir in ('tiles', 'dem', 'building_tiles'):
			cleanup_path = os.path.join(map_dir, cleanup_dir)
			if os.path.isdir(cleanup_path):
				shutil.rmtree(cleanup_path)
		for cleanup_file in ('buildings.geojson', 'metadata.json'):
			cleanup_path = os.path.join(map_dir, cleanup_file)
			if os.path.isfile(cleanup_path):
				os.remove(cleanup_path)

		progress("Installing world into simulator assets...")
		install_world_in_assets(map_name, map_dir)

		task_status["status"] = "completed"
		task_status["messages"].append("World generated successfully.")
		print("Gazebo world generation completed successfully.")

	except Exception as e:
		task_status["status"] = "failed"
		task_status["messages"].append(f"Error: {e}")
		print(f"Error during processing: {e}")



@app.route('/task-status', methods=['GET'])
def task_status_endpoint():
	global task_status
	messages = task_status["messages"]
	task_status["messages"] = []
	return jsonify({"code": 200, "message": {"status": task_status["status"], "messages": messages}})


@app.route('/download-tile', methods=['POST'])
def download_tile():
	postvars = request.form
	x = int(postvars['x'])
	y = int(postvars['y'])
	zoom = int(postvars['z'])
	map_name = str(postvars['mapName'])
	source = str(postvars['source'])
	api_key = str(postvars.get('mapboxApiKey', ''))

	file_path = os.path.join(get_map_dir(map_name), 'tiles', f"[{zoom},{y},{x}].png")

	if os.path.isfile(file_path):
		return jsonify({"code": 200, "message": "Tile already exists"})

	os.makedirs(os.path.dirname(file_path), exist_ok=True)
	code = Utils.download_file(source, file_path, x, y, zoom, api_key)

	if code == 200:
		return jsonify({"code": 200, "message": "Tile downloaded"})
	else:
		return jsonify({"code": code, "message": "Download failed"})


@app.route('/start-download', methods=['POST'])
def start_download():
	postvars = request.form
	map_name = postvars['mapName']
	zoom_level = int(postvars['maxZoom'])
	timestamp = int(postvars['timestamp'])
	polygon_vertices = json.loads(postvars['polygonVertices'])
	bounds = MapTileUtils.bounds_from_polygon(polygon_vertices)
	center = [(bounds[0] + bounds[2]) / 2, (bounds[1] + bounds[3]) / 2]
	launch_location = list(map(float, postvars['launchLocation'].split(",")))
	include_buildings = postvars.get('includeBuildings', 'false').lower() == 'true'
	include_helipad = postvars.get('includeHelipad', 'false').lower() == 'true'
	helipad_height = float(postvars.get('helipadHeight', 3.0))
	gazebo_version = postvars.get('gazeboVersion', 'harmonic')
	target_heightmap_size_raw = postvars.get('targetHeightmapSize', 'auto')
	dem_resolution = min(zoom_level, GlobalParam.DEM_RESOLUTION)


	output_dir = get_map_dir(map_name)
	if os.path.exists(output_dir):
		shutil.rmtree(output_dir)
	os.makedirs(output_dir)

	metadata = {
		"name": map_name,
		"polygon_vertices": polygon_vertices,
		"bounds": ','.join(map(str, bounds)),
		"center": ','.join(map(str, center)),
		"zoom_level": zoom_level,
		"dem_resolution": dem_resolution,
		"launch_location": ','.join(map(str, launch_location)),
		"include_buildings": include_buildings,
		"include_helipad": include_helipad,
		"helipad_height": helipad_height,
		"gazebo_version": gazebo_version,
		"target_heightmap_size_setting": target_heightmap_size_raw,
		"timestamp": timestamp,
	}
	with open(os.path.join(output_dir, 'metadata.json'), 'w') as f:
		json.dump(metadata, f, indent=2)

	global task_status
	task_status = {"status": "idle", "messages": []}
	return jsonify({"code": 200, "message": "Metadata written"})


@app.route('/end-download', methods=['POST'])
def end_download():
	postvars = request.form
	map_name = postvars['mapName']
	zoom_level = int(postvars['maxZoom'])
	polygon_vertices = json.loads(postvars['polygonVertices'])
	bounds = MapTileUtils.bounds_from_polygon(polygon_vertices)
	include_buildings = postvars.get('includeBuildings', 'false').lower() == 'true'
	include_helipad = postvars.get('includeHelipad', 'false').lower() == 'true'
	helipad_height = float(postvars.get('helipadHeight', 3.0))
	gazebo_version = postvars.get('gazeboVersion', 'harmonic')
	heightmap_z_resolution = 255 if gazebo_version == 'fortress' else 65535
	api_key = postvars.get('mapboxApiKey', '')
	dem_resolution = min(zoom_level, GlobalParam.DEM_RESOLUTION)

	target_heightmap_size_raw = postvars.get('targetHeightmapSize', 'auto')
	if target_heightmap_size_raw == 'auto':
		target_heightmap_size = compute_auto_heightmap_size(bounds, dem_resolution)
	else:
		target_heightmap_size = int(target_heightmap_size_raw)

	thread = threading.Thread(target=process_end_download, args=(map_name, bounds, zoom_level, dem_resolution, include_buildings, polygon_vertices, api_key, heightmap_z_resolution, gazebo_version, target_heightmap_size, include_helipad, helipad_height))
	thread.start()

	return jsonify({"code": 200, "message": "Download ended"})


@app.route('/valid-heightmap-sizes', methods=['GET'])
def valid_heightmap_sizes():
	return jsonify({"code": 200, "sizes": GlobalParam.VALID_HEIGHTMAP_SIZES})


@app.route('/estimate-texture-sizes', methods=['POST'])
def estimate_texture_sizes():
	postvars = request.form
	polygon_vertices = json.loads(postvars['polygonVertices'])
	zoom_level = int(postvars['zoomLevel'])
	tile_source = postvars.get('tileSource', '')
	dem_resolution = min(zoom_level, GlobalParam.DEM_RESOLUTION)
	bounds = MapTileUtils.bounds_from_polygon(polygon_vertices)

	# DEM tiles from Mapbox terrain-dem-v1 are 512×512px
	dem_tiles = MapTileUtils.get_max_tilenumber(bounds, dem_resolution)
	dem_x_count = dem_tiles['northeast'][0] - dem_tiles['northwest'][0] + 1
	dem_y_count = dem_tiles['southwest'][1] - dem_tiles['northwest'][1] + 1
	natural_hm_w = dem_x_count * 512
	natural_hm_h = dem_y_count * 512

	# Satellite tiles: 512px if @2x URL, 256px otherwise
	sat_tile_px = 512 if '@2x' in tile_source else 256
	sat_tiles = MapTileUtils.get_max_tilenumber(bounds, zoom_level)
	sat_x_count = sat_tiles['northeast'][0] - sat_tiles['northwest'][0] + 1
	sat_y_count = sat_tiles['southwest'][1] - sat_tiles['northwest'][1] + 1
	natural_tex_padded = max(sat_x_count * sat_tile_px, sat_y_count * sat_tile_px)

	auto_size = HeightmapGenerator.get_nearest_map_size(max(natural_hm_w, natural_hm_h))

	return jsonify({
		"code": 200,
		"natural_heightmap_width": natural_hm_w,
		"natural_heightmap_height": natural_hm_h,
		"auto_heightmap_size": auto_size,
		"valid_heightmap_sizes": GlobalParam.VALID_HEIGHTMAP_SIZES,
		"natural_texture_padded": natural_tex_padded
	})


@app.route('/polygon-info', methods=['POST'])
def polygon_info():
	postvars = request.form
	polygon_vertices = json.loads(postvars['polygonVertices'])
	zoom_level = int(postvars['zoomLevel'])
	area_sq_m = MapTileUtils.polygon_area_sq_m(polygon_vertices)
	tile_count = MapTileUtils.count_polygon_tiles(polygon_vertices, zoom_level)
	return jsonify({"code": 200, "area_sq_m": area_sq_m, "tile_count": tile_count})


@app.route('/download-world', methods=['GET'])
def download_world():
	map_name = valid_world_name(request.args.get('mapName', ''))
	if not map_name:
		return jsonify({"code": 400, "message": "A valid mapName is required."}), 400

	map_dir = get_map_dir(map_name)
	world_file = os.path.join(map_dir, f"{map_name}.world")

	if not os.path.isfile(world_file):
		return jsonify({"code": 404, "message": "World file not found"}), 404

	include_intermediary = request.args.get('includeIntermediary', 'false').lower() == 'true'

	buf = io.BytesIO()
	with zipfile.ZipFile(buf, 'w', zipfile.ZIP_DEFLATED) as zf:
		for root, dirs, files in os.walk(map_dir):
			if 'tiles' in dirs:
				dirs.remove('tiles')
			for fname in files:
				if not fname.endswith('.zip'):
					fpath = os.path.join(root, fname)
					arcname = os.path.relpath(fpath, map_dir)
					zf.write(fpath, arcname)
		if include_intermediary:
			tiles_path = os.path.join(map_dir, 'tiles')
			for root, _dirs, files in os.walk(tiles_path):
				for fname in files:
					fpath = os.path.join(root, fname)
					relpath = os.path.relpath(fpath, tiles_path)
					zf.write(fpath, os.path.join(map_name, 'tiles', relpath))
	buf.seek(0)
	archive_path = None
	try:
		archive_path = save_world_archive_in_assets(map_name, buf.getvalue())
		install_world_in_assets(map_name, map_dir)
	except (OSError, ValueError, RuntimeError) as exc:
		app.logger.exception('Could not save generated world %s in simulator assets', map_name)
		return jsonify({"code": 500, "message": f"Could not save world into simulator assets: {exc}"}), 500
	finally:
		if archive_path is not None:
			archive_path.unlink(missing_ok=True)
	return send_file(buf, mimetype='application/zip', as_attachment=True, download_name=f"{map_name}.zip")


@app.route('/start-gazebo-world', methods=['POST'])
def start_gazebo_world():
	data = request.get_json(silent=True) or {}
	assets_root = Path(os.environ.get('SIMULATOR_ASSETS_PATH', '/simulator-assets')).resolve()
	world_path = data.get('worldPath')
	if not world_path:
		# Keep compatibility with the generated-world button on older browser pages.
		map_name = valid_world_name(data.get('mapName', ''))
		if not map_name:
			return jsonify({"code": 400, "message": "Select a valid world."}), 400
		world_path = f'{map_name}/{map_name}.world'

	resolved = get_asset_world_path(world_path)
	if resolved is None:
		return jsonify({"code": 400, "message": "This world is missing valid GPS coordinates. Select a georeferenced world from the list."}), 400
	world_file, world_details = resolved
	asset_world_path = world_file.relative_to(assets_root).as_posix()
	world_name = world_details['worldName']

	image = os.environ.get('GAZEBO_RUNTIME_IMAGE', 'simulator-gazebo:local')
	host_assets = os.environ.get('SIMULATOR_ASSETS_HOST_PATH', '')
	host_logs = os.environ.get('SIMULATOR_LOGS_HOST_PATH', '')
	if not host_assets or not host_logs:
		return jsonify({"code": 503, "message": "Simulator asset and log folders are not configured."}), 503

	slug = re.sub(r'[^a-zA-Z0-9_.-]+', '-', world_file.stem).strip('-.').lower() or 'world'
	container_name = f"gazebo-terrain-{slug[:32]}-{time.time_ns():x}"
	partition = f"terrain-{slug[:24]}-{time.time_ns():x}"
	gui_enabled = os.environ.get('GAZEBO_GUI', 'false').lower() == 'true'
	binds = [
		f'{host_assets}:/opt/simulator/assets:ro',
		f'{host_logs}:/var/log/oulu-simulation:rw',
	]
	if gui_enabled:
		binds.append('/tmp/.X11-unix:/tmp/.X11-unix:rw')
	device_requests = []
	if gui_enabled:
		device_requests.append({"Driver": "nvidia", "Count": -1, "Capabilities": [["gpu"]]})

	container_config = {
		"Image": image,
		"Entrypoint": ["/opt/simulator/entrypoint-gazebo.sh"],
		"Env": [
			f'GZ_WORLD_SDF=/opt/simulator/assets/{asset_world_path}',
			f'GZ_WORLD={world_name}',
			f'GZ_PARTITION={partition}',
			f'GAZEBO_GUI={str(gui_enabled).lower()}',
			f'DISPLAY={os.environ.get("DISPLAY", "")}',
			'NVIDIA_DRIVER_CAPABILITIES=all',
			'QT_X11_NO_MITSHM=1',
			f'LAST_SIM_RUN_LOG_DIR=/var/log/oulu-simulation/terrain-world-logs/{container_name}',
		],
		"Labels": {"com.simulator.generated-world": world_name},
		"Tty": True,
		"HostConfig": {
			"NetworkMode": "host",
			"Binds": binds,
			"RestartPolicy": {"Name": "no"},
			"DeviceRequests": device_requests,
		},
	}
	try:
		created = docker_api_request(
			'POST',
			f'/containers/create?name={quote(container_name)}',
			container_config,
			expected=(201,),
		)
		container_id = created['Id']
		docker_api_request('POST', f'/containers/{container_id}/start', expected=(204,))
	except (OSError, RuntimeError, KeyError) as exc:
		app.logger.exception('Could not start Gazebo for world %s', asset_world_path)
		return jsonify({"code": 500, "message": f"Could not start Gazebo: {exc}"}), 500

	return jsonify({
		"code": 200,
		"message": "Gazebo started with the selected world.",
		"containerName": container_name,
		"containerId": container_id[:12],
		"worldName": world_name,
	}), 200


@app.route('/', defaults={'path': 'index.html'})
@app.route('/<path:path>')
def serve_static(path):
	file_dir = os.path.join(str(Path(__file__).resolve().parent), 'frontend')
	mime_type, _ = mimetypes.guess_type(path)
	return send_from_directory(file_dir, path, mimetype=mime_type)

if __name__ == '__main__':
	print("Starting Flask server...")
	app.run(host='0.0.0.0', port=8080, threaded=True)
