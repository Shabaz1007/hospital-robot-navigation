#!/bin/bash
# One-time setup of the hospital robot project inside an Ubuntu 24.04 (ARM) VM.
# Installs ROS 2 Jazzy + Gazebo Harmonic + Nav2, copies your two packages from the
# Mac (VMware shared folder), builds them, and adds a desktop-friendly run script.
#
# Run inside Ubuntu:  bash /mnt/hgfs/ros2_ws/src/hospital_robot_gazebo/vm/setup_ubuntu_vm.sh
set -e
SRC_MAC=${SRC_MAC:-/mnt/hgfs/ros2_ws/src}     # your Mac's ~/ros2_ws/src via VMware sharing
WS=$HOME/ros2_ws

step() { echo; echo "==================== $* ===================="; }

step "1/6 Checking the shared folder from the Mac"
if [ ! -d "$SRC_MAC/hospital_robot_gazebo" ]; then
  sudo mkdir -p /mnt/hgfs
  sudo vmhgfs-fuse .host:/ /mnt/hgfs -o allow_other || true
fi
[ -d "$SRC_MAC/hospital_robot_gazebo" ] && [ -d "$SRC_MAC/hospital_robot_description" ] || {
  echo "!! Can't see $SRC_MAC. In VMware Fusion: Virtual Machine > Settings > Sharing >"
  echo "   turn on Shared Folders and add your Mac folder  ~/ros2_ws  , then run this again."; exit 1; }

step "2/6 Base packages + locale"
sudo apt-get update
sudo apt-get install -y software-properties-common curl locales open-vm-tools-desktop
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe

step "3/6 Adding the ROS 2 apt repository"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
                           | grep -F "tag_name" | awk -F\" '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
sudo apt-get update

step "4/6 Installing ROS 2 Jazzy, Gazebo Harmonic, Nav2 (this takes a while)"
sudo apt-get install -y \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander ros-jazzy-slam-toolbox ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-teleop-twist-keyboard ros-jazzy-foxglove-bridge \
  python3-colcon-common-extensions

step "5/6 Copying your packages from the Mac and building"
mkdir -p $WS/src
rsync -a --delete "$SRC_MAC/hospital_robot_description/" $WS/src/hospital_robot_description/
rsync -a --delete "$SRC_MAC/hospital_robot_gazebo/"      $WS/src/hospital_robot_gazebo/
# files coming from the Mac share lose their "executable" flag; ros2 run needs it
chmod +x $WS/src/hospital_robot_gazebo/scripts/*.py $WS/src/hospital_robot_gazebo/*.sh $WS/src/hospital_robot_gazebo/vm/*.sh
source /opt/ros/jazzy/setup.bash
cd $WS && colcon build --symlink-install

step "6/6 Shell setup"
grep -q "ros2_ws/install/setup.bash" ~/.bashrc || cat >> ~/.bashrc <<'EOF'

# --- hospital robot project ---
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
alias hospital_demo='bash ~/ros2_ws/src/hospital_robot_gazebo/vm/run_vm_demo.sh'
alias hospital_sync='rsync -a /mnt/hgfs/ros2_ws/src/hospital_robot_gazebo/ ~/ros2_ws/src/hospital_robot_gazebo/ && chmod +x ~/ros2_ws/src/hospital_robot_gazebo/scripts/*.py ~/ros2_ws/src/hospital_robot_gazebo/vm/*.sh && echo synced'
EOF

echo
echo "All done. Open a NEW terminal and run:   hospital_demo"
echo "(Gazebo and RViz open as normal windows; the robot drives Reception -> Ward A -> Reception.)"
