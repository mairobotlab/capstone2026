#!/bin/bash
# A Jazzy container standing in for CHEST: every mascot package built (host network, domain 98)
name=mascot_c_jazzy
docker rm -f $name >/dev/null 2>&1
docker run -d --name $name --net=host -e ROS_DOMAIN_ID=98 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /home/leesg17/Github/MASCOT/software/ros2/src:/src:ro -v /home/leesg17/Github/MASCOT/research/hw_1212/xdistro:/x \
  ros:jazzy-ros-base sleep infinity >/dev/null
docker exec $name bash -c "apt-get update -qq >/dev/null && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-tf2-ros-py ros-jazzy-tf2-geometry-msgs python3-opencv python3-yaml python3-numpy >/tmp/apt.log 2>&1; echo apt \$?; \
  mkdir -p /ws/src && for p in mascot_base mascot_interfaces mascot_robot mascot_perception mascot_skills mascot_mission; do cp -r /src/\$p /ws/src/; done && \
  cd /ws && . /opt/ros/jazzy/setup.bash && colcon build --packages-select mascot_base mascot_interfaces mascot_robot mascot_perception mascot_skills mascot_mission >/tmp/build.log 2>&1; tail -3 /tmp/build.log"
