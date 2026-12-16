#!/usr/bin/env bash
# One-time setup of a new Ubuntu 22.04 PC for flying the Crazyflie with OptiTrack.
#
# Usage (from inside the unpacked crazyflie_test folder):
#     bash setup_new_pc.sh
#
# What it does:
#   1. Lets your user use the Crazyradio without sudo (udev rules)
#   2. Installs the needed apt + pip packages (ROS 2 Humble must already be installed)
#   3. Creates the workspace ~/ros2_ws and downloads Crazyswarm2 + motion_capture_tracking
#   4. Copies this package into the workspace and builds everything
#   5. Adds the "source" lines to ~/.bashrc so every new terminal is ready
# It is safe to run again: finished steps are skipped.

set -euo pipefail

WS="$HOME/ros2_ws"
PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

step() { echo; echo "=== $* ==="; }

if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "ROS 2 Humble is not installed. Install it first:"
    echo "  https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
    exit 1
fi
set +u; source /opt/ros/humble/setup.bash; set -u

step "1/5 Crazyradio USB permissions"
sudo groupadd -f plugdev
sudo usermod -a -G plugdev "$USER"
sudo tee /etc/udev/rules.d/99-bitcraze.rules > /dev/null <<'EOF'
# Crazyradio (normal operation)
SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="7777", MODE="0664", GROUP="plugdev"
# Bootloader
SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="0101", MODE="0664", GROUP="plugdev"
# Crazyflie (over USB)
SUBSYSTEM=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE="0664", GROUP="plugdev"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger

step "2/5 System and Python packages"
sudo apt update
sudo apt install -y git python3-pip libboost-program-options-dev libusb-1.0-0-dev \
    ros-humble-tf-transformations python3-colcon-common-extensions
pip3 install --user cflib transforms3d rowan nicegui

step "3/5 Download Crazyswarm2 and motion_capture_tracking into $WS/src"
mkdir -p "$WS/src"
cd "$WS/src"
[ -d crazyswarm2 ] || git clone --recursive https://github.com/IMRCLab/crazyswarm2
[ -d motion_capture_tracking ] || \
    git clone --branch ros2 --recursive https://github.com/IMRCLab/motion_capture_tracking.git

step "4/5 Copy crazyflie_test and build (takes 5-15 minutes)"
if [ "$PKG_DIR" != "$WS/src/crazyflie_test" ]; then
    rm -rf "$WS/src/crazyflie_test"
    cp -r "$PKG_DIR" "$WS/src/crazyflie_test"
fi
cd "$WS"
colcon build --symlink-install

step "5/5 Make every new terminal load ROS 2 and the workspace"
grep -qxF 'source /opt/ros/humble/setup.bash' ~/.bashrc || \
    echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
grep -qxF "source $WS/install/setup.bash" ~/.bashrc || \
    echo "source $WS/install/setup.bash" >> ~/.bashrc

echo
echo "Done. Next:"
echo "  1. Log out and back in (needed for the Crazyradio permissions)."
echo "  2. Set this PC's wired IP on the OptiTrack network (e.g. 192.168.77.5/24),"
echo "     then check:  ping 192.168.77.1"
echo "  3. Fly:  ros2 launch crazyflie_test bringup.launch.py mode:=real   (or mode:=crazysim)"
echo "          then, in a second terminal:  ros2 run crazyflie_test hello_world"
