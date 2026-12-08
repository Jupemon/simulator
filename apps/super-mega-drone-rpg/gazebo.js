import { spawn } from 'node:child_process';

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

async function stopAndRemoveContainer(name) {
  try { await runDocker(['stop', '-t', '5', name]); } catch {}
  try { await runDocker(['rm', '-f', name]); } catch {}
}

/**
 * Start (or replace) a Gazebo container for a given world.
 * Intended to be reusable by simulator apps that control Gazebo via docker.sock.
 */
export async function startGazeboWorldContainer({
  containerName,
  image = 'simulator-gazebo:local',
  worldSdf,
  worldName,
  partition = 'oulu-simulation',
  hostAssetsPath,
  hostLogsPath,
  hostLastSimRunLogsPath = '',
  gui = false,
  display = '',
  extraEnv = {},
  extraBinds = [],
  labels = {},
}) {
  if (!hostAssetsPath || !hostLogsPath) {
    throw new Error('hostAssetsPath and hostLogsPath are required to start Gazebo.');
  }
  if (!worldSdf || !worldName) throw new Error('worldSdf and worldName are required.');

  await stopAndRemoveContainer(containerName);

  const binds = [
    `${hostAssetsPath}:/opt/simulator/assets:ro`,
    `${hostLogsPath}:/var/log/oulu-simulation`,
    ...extraBinds,
  ];
  if (hostLastSimRunLogsPath) binds.push(`${hostLastSimRunLogsPath}:/var/log/last_sim_run_logs:rw`);
  if (gui) binds.push('/tmp/.X11-unix:/tmp/.X11-unix:rw');

  const args = [
    'run', '-d',
    '--name', containerName,
    '--network', 'host',
    '--tty',
    '--restart', 'unless-stopped',
    '--gpus', 'all',
  ];
  for (const [k, v] of Object.entries({ 'com.simulator.managed-by': 'simulator', ...labels })) {
    args.push('--label', `${k}=${v}`);
  }
  for (const bind of binds) args.push('-v', bind);

  const env = {
    GZ_PARTITION: partition,
    DISPLAY: display,
    NVIDIA_DRIVER_CAPABILITIES: 'all',
    QT_X11_NO_MITSHM: '1',
    GAZEBO_GUI: gui ? 'true' : 'false',
    GZ_WORLD_SDF: worldSdf,
    GZ_WORLD: worldName,
    ...extraEnv,
  };
  for (const [k, v] of Object.entries(env)) args.push('-e', `${k}=${v}`);

  args.push('--entrypoint', '/opt/simulator/entrypoint-gazebo.sh', image);
  const containerId = await runDocker(args);
  return { containerName, containerId: containerId.slice(0, 12), worldName, worldSdf };
}
