#!/usr/bin/env bash
# Local Noetic runtime only. apt checks the downloads against its package index.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
dest="$here/../../../devel/.epygo_debug_deps"
if [[ -x /opt/ros/noetic/lib/plotjuggler/plotjuggler && -f /opt/ros/noetic/lib/plotjuggler_ros/libDataStreamROS.so ]]; then
    echo "系统已安装 PlotJuggler 和 ROS 插件。"
    exit 0
fi
tmp=$(mktemp -d)
trap 'rm -f -- "$tmp"/*.deb; rmdir -- "$tmp"' EXIT
cd "$tmp"
apt-get download ros-noetic-plotjuggler ros-noetic-plotjuggler-ros ros-noetic-ros-type-introspection libqt5websockets5
mkdir -p "$dest"
for package in ./*.deb; do
    dpkg-deb -x "$package" "$dest"
done
echo "PlotJuggler 已准备好，重新打开曲线即可。"
