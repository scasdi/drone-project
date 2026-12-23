"""Choose where to fly (CrazySim or the REAL drone) and which script, then run it.

Usage:
    ros2 run crazyflie_test fly                          # asks everything
    ros2 run crazyflie_test fly --mode crazysim figure8  # no questions, runs figure8 first
    ros2 run crazyflie_test fly --mode crazysim --debug  # + config/crazysim_debug.yaml

What it does:
  1. starts  ros2 launch crazyflie_test bringup.launch.py mode:=<mode>  (output in this terminal)
  2. waits until every enabled drone in the config publishes /<name>/pose
  3. shows a menu of this package's scripts; the chosen one runs with CF_MODE=<mode> set
  4. after a script ends (or Ctrl+C stops it) the menu comes back, simulator/server keep running
  5. q (or Ctrl+C in the menu) stops everything

Note: Ctrl+C on a script does NOT land the drone; it keeps its last command (e.g. hovering).
Emergency stop (cuts the motors):  ros2 service call /all/emergency std_srvs/srv/Empty
"""

import argparse
import os
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from crazyflie_test.config_merge import merge_yaml_files

PACKAGE = 'crazyflie_test'
MODES = ('crazysim', 'real')
MODE_CONFIG = {'real': 'real.yaml', 'crazysim': 'crazysim.yaml'}
NOT_A_FLIGHT_SCRIPT = {'fly'}
POSE_TIMEOUT_S = 90.0   # CrazySim needs ~10-20 s to start; the real drone a few seconds


def say(msg: str) -> None:
    print(f'\033[1;36m[fly]\033[0m {msg}', flush=True)


def ask(prompt: str) -> str:
    print(f'\033[1;36m[fly]\033[0m {prompt}', end='', flush=True)
    return input().strip()


def flight_scripts() -> list:
    """All runnable commands of this package (what `ros2 run crazyflie_test <tab>` shows)."""
    lib_dir = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE)
    return sorted(name for name in os.listdir(lib_dir)
                  if name not in NOT_A_FLIGHT_SCRIPT
                  and os.access(os.path.join(lib_dir, name), os.X_OK))


def enabled_drones(mode: str) -> list:
    config_dir = os.path.join(get_package_share_directory(PACKAGE), 'config')
    config = merge_yaml_files([os.path.join(config_dir, 'common.yaml'),
                               os.path.join(config_dir, MODE_CONFIG[mode])])
    return [name for name, robot in config['robots'].items() if robot.get('enabled')]


def choose_mode() -> str:
    while True:
        answer = ask('Where to run?   [1] CrazySim   [2] REAL drone : ').lower()
        if answer in ('1', 'crazysim', 'sim'):
            return 'crazysim'
        if answer in ('2', 'real'):
            return 'real'


def choose_script(scripts: list) -> str:
    """Return a script name, or '' to quit."""
    menu = '   '.join(f'[{i}] {name}' for i, name in enumerate(scripts, 1))
    while True:
        answer = ask(f'Which script?   {menu}   [q] quit : ').lower()
        if answer in ('q', 'quit', 'exit'):
            return ''
        if answer.isdigit() and 1 <= int(answer) <= len(scripts):
            return scripts[int(answer) - 1]
        if answer in scripts:
            return answer


def wait_for_poses(drones: list, bringup: subprocess.Popen) -> bool:
    """Wait until every drone has published /<name>/pose; False if bringup died or timed out."""
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data

    rclpy.init()
    node = rclpy.create_node('fly_wait_for_poses')
    seen = set()
    for name in drones:
        node.create_subscription(PoseStamped, f'/{name}/pose',
                                 lambda _msg, n=name: seen.add(n), qos_profile_sensor_data)
    say(f'waiting for {", ".join(drones)} to publish their pose ...')
    deadline = time.monotonic() + POSE_TIMEOUT_S
    try:
        while len(seen) < len(drones):
            if bringup.poll() is not None:
                say('bringup stopped before the drones were ready (see its output above).')
                return False
            if time.monotonic() > deadline:
                missing = ', '.join(sorted(set(drones) - seen))
                say(f'no pose from {missing} after {POSE_TIMEOUT_S:g} s.')
                return False
            rclpy.spin_once(node, timeout_sec=0.5)
    except ExternalShutdownException:
        raise KeyboardInterrupt  # rclpy's own Ctrl+C handling: treat it like a normal Ctrl+C
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    say('all drones are publishing their pose.')
    return True


def stop_bringup(bringup: subprocess.Popen) -> None:
    """Ctrl+C the whole launch (simulator, firmware, server), escalating if it hangs."""
    if bringup.poll() is not None:
        return
    say('stopping simulator/server ...')
    for sig, wait_s in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        try:
            os.killpg(bringup.pid, sig)
        except ProcessLookupError:
            return
        try:
            bringup.wait(timeout=wait_s)
            return
        except subprocess.TimeoutExpired:
            continue


def run_script(name: str, mode: str) -> None:
    say(f'running {name} ({mode.upper()}) - Ctrl+C stops the script, not the drone')
    env = dict(os.environ, CF_MODE=mode)
    script = subprocess.Popen(['ros2', 'run', PACKAGE, name], env=env)
    try:
        code = script.wait()
    except KeyboardInterrupt:
        script.send_signal(signal.SIGINT)
        try:
            code = script.wait(timeout=5)
        except subprocess.TimeoutExpired:
            script.kill()
            code = script.wait()
        say(f'{name} interrupted.')
        return
    say(f'{name} finished (exit code {code}).')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--mode', choices=MODES, help='skip the "where to run" question')
    parser.add_argument('--debug', action='store_true',
                        help='crazysim only: also load config/crazysim_debug.yaml')
    parser.add_argument('script', nargs='?', help='script to run first (then the menu comes back)')
    args = parser.parse_args(argv)

    scripts = flight_scripts()
    if args.script and args.script not in scripts:
        parser.error(f'unknown script "{args.script}". Available: {", ".join(scripts)}')
    if args.debug and args.mode == 'real':
        parser.error('--debug is only for --mode crazysim')

    try:
        mode = args.mode or choose_mode()
    except (KeyboardInterrupt, EOFError):
        print()
        return 0
    drones = enabled_drones(mode)
    if not drones:
        say(f'no drone is enabled in config/{MODE_CONFIG[mode]}.')
        return 1

    launch_cmd = ['ros2', 'launch', PACKAGE, 'bringup.launch.py', f'mode:={mode}']
    if args.debug and mode == 'crazysim':
        launch_cmd.append('sim_debug:=true')
    say(f'starting: {" ".join(launch_cmd)}')
    # Own process group: Ctrl+C in this terminal reaches the script, not the launch.
    bringup = subprocess.Popen(launch_cmd, start_new_session=True)

    try:
        if not wait_for_poses(drones, bringup):
            return 1
        script = args.script
        while True:
            if not script:
                script = choose_script(scripts)
                if not script:
                    break
            if bringup.poll() is not None:
                say('simulator/server has stopped - quitting.')
                return 1
            run_script(script, mode)
            script = None
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        stop_bringup(bringup)
    say('done.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
