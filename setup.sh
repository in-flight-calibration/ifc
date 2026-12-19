#!/bin/bash

set -e
sudo apt update
sudo apt install libeigen3-dev -y
sudo apt install libceres-dev -y
sudo apt install libgdal-dev -y
sudo apt install python3-pyproj -y
sudo apt install atop -y

cd "$(dirname "$0")"
source "/opt/ros/$(ls /opt/ros | sort -V | tail -n 1)/setup.bash"
rosdep update
rosdep install --from-paths src --ignore-src -y
