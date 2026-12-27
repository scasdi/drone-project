"""Start everything a flight script needs, on the REAL drones or in CrazySim.

Usage:
    ros2 launch crazyflie_test bringup.launch.py mode:=real
    ros2 launch crazyflie_test bringup.launch.py mode:=crazysim
    ros2 launch crazyflie_test bringup.launch.py mode:=crazysim sim_debug:=true   # + debug topics/gains
    ros2 launch crazyflie_test bringup.launch.py mode:=crazysim map:=maze         # + obstacle map
Then, in a second terminal:  ros2 run crazyflie_test hello_world

mode:=real      Crazyswarm2 server (backend cpp by default) + OptiTrack bridge.
                Config = config/common.yaml + config/real.yaml
                motive_ip: IP of the OptiTrack (Motive) PC. Default comes from config/motion_capture.yaml.
                local_ip:  IP of THIS PC on the OptiTrack network. "auto" (default) asks the OS
                           which local address it would use to reach motive_ip.
mode:=crazysim  Starts CrazySim (MuJoCo + one firmware process per enabled drone), waits until
                every firmware is connected (or sim_wait seconds, default 15), then starts the
                Crazyswarm2 server (backend cflib).
                No motion capture. Needs a desktop session (the MuJoCo window).
                Config = config/common.yaml + config/crazysim.yaml (+ config/crazysim_debug.yaml
                with sim_debug:=true)
                map: free (default: the layout's own world) | forest | gates | layers | maze
                     -> maps/scene_<map>.xml (see maps/README.md)

There is deliberately no default mode, so a real flight never starts by accident.
"""

import os
import socket
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from crazyflie_test.config_merge import merge_yaml_files, write_merged_config

PACKAGE = 'crazyflie_test'
MODES = ('real', 'crazysim')
DEFAULT_BACKEND = {'real': 'cpp', 'crazysim': 'cflib'}

# Inside the CrazySim folder: where its MuJoCo launch scripts live
CRAZYSIM_LAUNCH_SUBDIR = 'crazyflie-firmware/tools/crazyflie-simulation/simulator_files/mujoco/launch'

# map:=<name> -> scene file in this package's maps/ folder (None = the layout's own world)
MAPS = {
    'free': None,
    'forest': 'scene_forest.xml',
    'gates': 'scene_gates.xml',
    'layers': 'scene_layers.xml',
    'maze': 'scene_maze.xml',
}


def detect_local_ip(remote_ip: str) -> str:
    """Return the local IP address the OS would use to reach remote_ip (no packet is sent)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect((remote_ip, 1))
        return s.getsockname()[0]


def arg(context, name: str) -> str:
    return LaunchConfiguration(name).perform(context)


def is_true(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def crazyswarm_server(context, crazyflies_yaml: str, motion_capture_yaml: str,
                      backend: str, mocap: bool):
    """Include the upstream Crazyswarm2 launch with our merged config."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('crazyflie'), 'launch', 'launch.py')),
        launch_arguments={
            'crazyflies_yaml_file': crazyflies_yaml,
            'motion_capture_yaml_file': motion_capture_yaml,
            'backend': backend,
            'mocap': str(mocap),
            'rviz': arg(context, 'rviz'),
            'debug': 'False',  # upstream's "debug" = run the cpp server under gdb; never wanted here
        }.items(),
    )


# ---------------------------------------------------------------------------- real

def setup_real(context, config_dir: str, backend: str):
    layers = [os.path.join(config_dir, f) for f in ('common.yaml', 'real.yaml')]
    crazyflies_yaml = write_merged_config(layers, prefix='crazyflies_real_')

    with open(os.path.join(config_dir, 'motion_capture.yaml')) as f:
        mocap = yaml.safe_load(f)
    params = mocap['/motion_capture_tracking']['ros__parameters']

    motive_ip = arg(context, 'motive_ip') or params['hostname']
    local_ip = arg(context, 'local_ip')
    if local_ip in ('', 'auto'):
        try:
            local_ip = detect_local_ip(motive_ip)
        except OSError as e:
            raise RuntimeError(
                f'Cannot find a network route to the Motive PC at {motive_ip}: {e}. '
                'Is the Ethernet cable to the OptiTrack network plugged in and configured?'
            ) from e
    params['hostname'] = motive_ip
    params['interface_ip'] = local_ip

    # Crazyswarm2 takes a file path, so write the filled-in config to a temp file.
    fd, motion_capture_yaml = tempfile.mkstemp(prefix='motion_capture_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(mocap, f)

    return [
        LogInfo(msg=f'[{PACKAGE}] mode REAL | backend {backend} | '
                    f'Motive PC: {motive_ip}   this PC: {local_ip}'),
        LogInfo(msg=f'[{PACKAGE}] config: {crazyflies_yaml}'),
        crazyswarm_server(context, crazyflies_yaml, motion_capture_yaml, backend, mocap=True),
    ]


# ------------------------------------------------------------------------ crazysim

def setup_crazysim(context, config_dir: str, backend: str):
    if backend == 'cpp':
        raise RuntimeError('backend:=cpp cannot talk to CrazySim (no udp:// support). '
                           'Use the default (cflib) for mode:=crazysim.')

    files = ['common.yaml', 'crazysim.yaml']
    if is_true(arg(context, 'sim_debug')):
        files.append('crazysim_debug.yaml')
    layers = [os.path.join(config_dir, f) for f in files]
    crazyflies_yaml = write_merged_config(layers, prefix='crazyflies_crazysim_')
    config = merge_yaml_files(layers)

    # Which drones the simulator has to spawn. It serves cf_1..cf_N in order (port 19850+k),
    # so the enabled drones must be the first N entries of crazysim.yaml.
    names = list(config['robots'])
    enabled = [n for n in names if config['robots'][n].get('enabled')]
    if not enabled:
        raise RuntimeError('No drone is enabled in config/crazysim.yaml.')
    if enabled != names[:len(enabled)]:
        raise RuntimeError(f'Enabled drones {enabled} must be the first ones in config/crazysim.yaml '
                           '(cf_1, cf_1+cf_2, ...): the simulator serves the ports in order.')

    crazysim_dir = os.path.expanduser(arg(context, 'crazysim_dir'))
    launch_dir = os.path.join(crazysim_dir, CRAZYSIM_LAUNCH_SUBDIR)
    if not os.path.isdir(launch_dir):
        raise RuntimeError(f'CrazySim launch scripts not found in {launch_dir}. '
                           'Set crazysim_dir:=<folder that contains crazyflie-firmware>.')

    model = arg(context, 'sim_model')
    layout = arg(context, 'sim_layout')
    if layout == 'auto':
        layout = 'single' if len(enabled) == 1 else 'square'
    x0, y0 = config['robots'][enabled[0]]['initial_position'][:2]
    if layout == 'single':
        sim_cmd = ['sitl_singleagent.sh', '-m', model, '-x', str(x0), '-y', str(y0)]
        num_agents = 1
    elif layout == 'square':
        sim_cmd = ['sitl_multiagent_square.sh', '-n', str(len(enabled)), '-m', model]
        num_agents = len(enabled)
    elif layout == 'obstacles':
        sim_cmd = ['sitl_multiagent_text.sh', '-m', model,
                   '-f', 'spawn_obstacles_4.txt', '-s', 'scene_obstacles.xml']
        num_agents = 4
    else:
        raise RuntimeError(f'Unknown sim_layout:={layout} (use auto, single, square or obstacles).')
    sim_cmd[0] = os.path.join(launch_dir, sim_cmd[0])

    # map:=<name> -> give the simulator our scene file (absolute path) with -s
    map_name = arg(context, 'map').strip().lower()
    if map_name not in MAPS:
        raise RuntimeError(f'Unknown map:={map_name} (use {", ".join(MAPS)}).')
    scene = MAPS[map_name]
    if scene is not None:
        if map_name == 'gates' and num_agents > 1:
            raise RuntimeError('map:=gates works with one drone only: one of its walls stands on '
                               'the spawn point (1, 0) of the multi-drone layouts.')
        scene_path = os.path.join(get_package_share_directory(PACKAGE), 'maps', scene)
        if not os.path.isfile(scene_path):
            raise RuntimeError(f'Map file {scene_path} not found. Rebuild the package '
                               '(colcon build --symlink-install --packages-select crazyflie_test).')
        if '-s' in sim_cmd:   # obstacles layout: replace its scene_obstacles.xml
            sim_cmd[sim_cmd.index('-s') + 1] = scene_path
        else:
            sim_cmd += ['-s', scene_path]

    # Run the simulator in its own process group, so Ctrl+C stops it together with all the
    # firmware processes it started (not just the top-level bash script).
    group_wrapper = ('setsid "$@" & pid=$!; '
                     'trap \'kill -INT -$pid 2>/dev/null; sleep 2; kill -TERM -$pid 2>/dev/null\' INT TERM; '
                     'wait $pid')
    simulator = ExecuteProcess(
        cmd=['bash', '-c', group_wrapper, 'crazysim', 'bash'] + sim_cmd,
        name='crazysim',
        output='screen',
        sigterm_timeout='5',
        # Python buffers its output when it is not printed to a terminal, so CrazySim's
        # "firmware connected" line may never reach us without this.
        additional_env={'PYTHONUNBUFFERED': '1'},
    )

    # Start the server when every firmware process has printed "firmware connected" (+3 s settle),
    # or after sim_wait seconds at the latest (whichever comes first, only once).
    motion_capture_yaml = os.path.join(config_dir, 'motion_capture.yaml')  # read, but mocap is off
    sim_wait = float(arg(context, 'sim_wait'))
    state = {'connected': 0, 'started': False}

    def start_server(reason: str, delay: float):
        state['started'] = True
        return [
            LogInfo(msg=f'[{PACKAGE}] {reason} -> starting Crazyswarm2 server in {delay:g} s'),
            TimerAction(period=delay, actions=[
                crazyswarm_server(context, crazyflies_yaml, motion_capture_yaml, backend, mocap=False)]),
        ]

    def on_sim_output(event):
        state['connected'] += event.text.decode(errors='ignore').count('firmware connected')
        if state['started'] or state['connected'] < num_agents:
            return None
        return start_server(f'{state["connected"]}/{num_agents} firmware connected', 3.0)

    def on_sim_wait_over(_context):
        if state['started']:
            return None
        return start_server(f'no "firmware connected" seen after {sim_wait:g} s, assuming the '
                            'simulator is up', 0.0)

    actions = [
        LogInfo(msg=f'[{PACKAGE}] mode CRAZYSIM | backend {backend} | layout {layout} | '
                    f'map {map_name} | model {model} | drones: {" ".join(enabled)}'
                    + (' | DEBUG topics/gains ON' if 'crazysim_debug.yaml' in files else '')),
        LogInfo(msg=f'[{PACKAGE}] config: {crazyflies_yaml}'),
        RegisterEventHandler(OnProcessIO(target_action=simulator,
                                         on_stdout=on_sim_output, on_stderr=on_sim_output)),
        simulator,
        TimerAction(period=sim_wait, actions=[OpaqueFunction(function=on_sim_wait_over)]),
    ]
    if layout == 'obstacles':
        actions.insert(0, LogInfo(msg=f'[{PACKAGE}] WARNING: spawn_obstacles_4.txt spawns at (0,0) (1,0) '
                                      '(0,-1) (-0.5,-1.3) but crazysim.yaml says (0,0) (1,0) (0,1) (1,1)'))
    return actions


# --------------------------------------------------------------------------- entry

def launch_setup(context):
    mode = arg(context, 'mode').strip().lower()
    if mode not in MODES:
        raise RuntimeError(f'Choose where to run: mode:=real or mode:=crazysim (got "{mode}").')
    backend = arg(context, 'backend') or DEFAULT_BACKEND[mode]
    config_dir = os.path.join(get_package_share_directory(PACKAGE), 'config')
    if mode == 'real':
        return setup_real(context, config_dir, backend)
    return setup_crazysim(context, config_dir, backend)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='',
                              description='Where to run: "real" or "crazysim" (required)'),
        DeclareLaunchArgument('backend', default_value='',
                              description='Crazyswarm2 server backend (default: cpp for real, cflib for crazysim)'),
        DeclareLaunchArgument('rviz', default_value='False', description='Also open RViz'),
        # real only
        DeclareLaunchArgument('motive_ip', default_value='',
                              description='[real] IP of the OptiTrack/Motive PC (default: from yaml)'),
        DeclareLaunchArgument('local_ip', default_value='auto',
                              description='[real] IP of this PC on the OptiTrack network, or "auto"'),
        # crazysim only
        DeclareLaunchArgument('sim_debug', default_value='false',
                              description='[crazysim] also merge config/crazysim_debug.yaml'),
        DeclareLaunchArgument('crazysim_dir', default_value='/mnt/Storage/simulator/CrazySim',
                              description='[crazysim] folder that contains crazyflie-firmware'),
        DeclareLaunchArgument('sim_model', default_value='cf2x_T350',
                              description='[crazysim] CrazySim drone model'),
        DeclareLaunchArgument('sim_layout', default_value='auto',
                              description='[crazysim] auto | single | square | obstacles'),
        DeclareLaunchArgument('map', default_value='free',
                              description='[crazysim] free | forest | gates | layers | maze '
                                          '(free = no extra obstacles; see maps/README.md)'),
        DeclareLaunchArgument('sim_wait', default_value='15',
                              description='[crazysim] start the server after this many seconds at the '
                                          'latest, even if "firmware connected" was not seen'),
        OpaqueFunction(function=launch_setup),
    ])
