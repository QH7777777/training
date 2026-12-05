#!/bin/bash
# 在独立进程中使用 Ubuntu / ROS 2 Humble 的系统环境启动课程仿真。
# 不修改当前终端的 Conda 环境或任何系统配置。
set -e

if [[ " $* " != *" --show-args "* ]] && pgrep -x gzserver >/dev/null; then
    echo "Gazebo 仿真已运行。请先在原启动终端按 Ctrl+C，待退出后再运行本脚本。" >&2
    exit 1
fi

export PATH=/opt/ros/humble/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
unset QT_QPA_PLATFORM_PLUGIN_PATH
source /opt/ros/humble/setup.bash

/usr/bin/python3 -c 'import rclpy; from lxml import etree; import gazebo_msgs' || {
    echo "系统 ROS 2 / Gazebo Python 依赖不完整，启动已停止。" >&2
    exit 1
}

export TURTLEBOT3_MODEL=waffle
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/opt/ros/humble/share/turtlebot3_gazebo/models
export GAZEBO_MODEL_DATABASE_URI=""
exec /usr/bin/python3 /opt/ros/humble/bin/ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False "$@"
