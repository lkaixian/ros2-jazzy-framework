# source this: system Python first, ROS, this workspace, and ~/.local/bin (llama-server)
export PATH=/usr/bin:$HOME/.local/bin:$PATH
. /opt/ros/jazzy/setup.bash
. "/home/ubuntu/ros2-jazzy-framework/install/setup.bash"
# Kobuki + RPLIDAR drivers and kobuki_ros_interfaces (the mux fails closed with "bumper-unavailable" without them)
[ -f "$HOME/ros2_ws/install/setup.bash" ] && . "$HOME/ros2_ws/install/setup.bash"
