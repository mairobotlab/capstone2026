#!/bin/bash
# setup_ctr.sh <distro>: a container with Cyclone DDS and mascot_interfaces built (host network, domain 99)
d=$1; name=mascot_xd_$d
docker rm -f $name >/dev/null 2>&1
docker run -d --name $name --net=host -e ROS_DOMAIN_ID=99 -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
  -v /home/leesg17/Github/MASCOT/software/ros2/src/mascot_interfaces:/src/mascot_interfaces:ro \
  -v /home/leesg17/Github/MASCOT/research/hw_1212/xdistro:/x ros:$d-ros-base sleep infinity >/dev/null
docker exec $name bash -c "apt-get update -qq >/dev/null && apt-get install -y -qq ros-$d-rmw-cyclonedds-cpp >/dev/null 2>&1; \
  mkdir -p /ws/src && cp -r /src/mascot_interfaces /ws/src/ && cd /ws && . /opt/ros/$d/setup.bash && \
  colcon build --packages-select mascot_interfaces >/tmp/build.log 2>&1; tail -2 /tmp/build.log"
