source /home/ros/.bashrc
source /opt/ros/jazzy/setup.bash
if [[ -f /home/ros/ros2_ws/install/setup.bash ]]; then
    source /home/ros/ros2_ws/install/setup.bash
fi
quitros() { exit; }
PS1='[ROS 2] \u@\h:\w\$ '
echo 'ROS 2 Jazzy preparado. quitros vuelve a la terminal de la Pi.'
