"""Start Crazyswarm2 (radio link + OptiTrack bridge) with this package's config files.

Usage:
    ros2 launch crazyflie_test launch.py                        # auto-detect everything
    ros2 launch crazyflie_test launch.py motive_ip:=192.168.77.1 local_ip:=192.168.77.5

motive_ip: IP of the OptiTrack (Motive) PC. Default comes from config/motion_capture.yaml.
local_ip:  IP of THIS PC on the OptiTrack network. "auto" (default) finds it by asking the
           operating system which local address it would use to reach motive_ip.
"""

import os
import socket
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

package_name = 'crazyflie_test'


def detect_local_ip(remote_ip: str) -> str:
    """Return the local IP address the OS would use to reach remote_ip (no packet is sent)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.connect((remote_ip, 1))
        return s.getsockname()[0]


def launch_setup(context):
    config_dir = os.path.join(get_package_share_directory(package_name), 'config')
    crazyflies_yaml_path = os.path.join(config_dir, 'crazyflies.yaml')
    motion_capture_yaml_path = os.path.join(config_dir, 'motion_capture.yaml')

    with open(motion_capture_yaml_path) as f:
        mocap = yaml.safe_load(f)
    params = mocap['/motion_capture_tracking']['ros__parameters']

    motive_ip = LaunchConfiguration('motive_ip').perform(context) or params['hostname']
    local_ip = LaunchConfiguration('local_ip').perform(context)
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
    fd, resolved_path = tempfile.mkstemp(prefix='motion_capture_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(mocap, f)

    return [
        LogInfo(msg=f'[crazyflie_test] Motive PC: {motive_ip}   this PC: {local_ip}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory('crazyflie'), 'launch', 'launch.py')
            ),
            launch_arguments={
                'crazyflies_yaml_file': crazyflies_yaml_path,
                'motion_capture_yaml_file': resolved_path,
                'rviz': LaunchConfiguration('rviz').perform(context),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motive_ip', default_value='',
                              description='IP of the OptiTrack/Motive PC (default: from yaml)'),
        DeclareLaunchArgument('local_ip', default_value='auto',
                              description='IP of this PC on the OptiTrack network, or "auto"'),
        DeclareLaunchArgument('rviz', default_value='False',
                              description='Also open RViz'),
        OpaqueFunction(function=launch_setup),
    ])
