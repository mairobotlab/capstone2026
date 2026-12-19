#!/bin/bash
# Fast PC-to-Raspberry-Pi code sync, rebuild, and service restart for rapid sim2real iteration.
#
# Usage:
#   software/ros2/pi/deploy_pi.sh head                       # sync ROS 2 packages & pi scripts to HEAD
#   software/ros2/pi/deploy_pi.sh head --build --restart     # sync, colcon build, and restart mascot-robot.service
#   software/ros2/pi/deploy_pi.sh head --mode bench --restart
#   software/ros2/pi/deploy_pi.sh all --build --restart      # deploy to head, chest, and abdomen
#   software/ros2/pi/deploy_pi.sh head --host 192.168.1.42   # override IP (e.g. office Wi-Fi DHCP)
#   SSHPASS=... software/ros2/pi/deploy_pi.sh chest --host 192.168.0.31 --build   # password login (no ssh key yet)
set -euo pipefail

usage() {
    echo "usage: deploy_pi.sh <head|chest|abdomen|all> [--user mascot] [--host IP] [--remote-dir ~/MASCOT] [--build] [--restart] [--mode bench|mission] [--dry-run]"
    exit 1
}

[ $# -ge 1 ] || usage
TARGET=$1; shift
case $TARGET in head|chest|abdomen|all) ;; *) usage ;; esac

PI_USER="mascot"
HOST_OVERRIDE=""
REMOTE_DIR="~/MASCOT"
DO_BUILD=0
DO_RESTART=0
SET_MODE=""
DRY_RUN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --user) PI_USER="$2"; shift 2 ;;
        --host) HOST_OVERRIDE="$2"; shift 2 ;;
        --remote-dir) REMOTE_DIR="$2"; shift 2 ;;
        --build) DO_BUILD=1; shift ;;
        --restart) DO_RESTART=1; shift ;;
        --mode) SET_MODE="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        *) echo "unknown option: $1"; usage ;;
    esac
done

HERE=$(cd "$(dirname "$0")" && pwd)
ROS2_DIR=$(cd "$HERE/.." && pwd)
# shellcheck source=fleet.env
source "$HERE/fleet.env"

RSYNC_OPTS=(-avz --delete --exclude '__pycache__' --exclude '*.pyc' --exclude '.pytest_cache' --exclude 'wifi.env' --exclude 'laptop.env' --exclude 'cyclonedds.xml')
[ "$DRY_RUN" -eq 1 ] && RSYNC_OPTS+=(--dry-run)
SSH=(ssh ${SSH_BIND:+-b "$SSH_BIND"})      # SSHPASS=<password> in the environment: password login (no key on the Pi yet)
if [ -n "${SSHPASS:-}" ]; then
    SSH=(sshpass -e ssh ${SSH_BIND:+-b "$SSH_BIND"} -o PubkeyAuthentication=no -o StrictHostKeyChecking=accept-new)
    RSYNC_OPTS+=(-e "sshpass -e ssh ${SSH_BIND:+-b $SSH_BIND} -o PubkeyAuthentication=no -o StrictHostKeyChecking=accept-new")
elif [ -n "${SSH_BIND:-}" ]; then
    RSYNC_OPTS+=(-e "ssh -b $SSH_BIND")
fi

deploy_one() {
    local r=$1
    local var="${r^^}_IP"
    local host="${HOST_OVERRIDE:-${!var}}"
    echo "=== Deploying to ${r} (${PI_USER}@${host}:${REMOTE_DIR}) ==="
    "${SSH[@]}" "${PI_USER}@${host}" "mkdir -p ${REMOTE_DIR}/software/ros2/src ${REMOTE_DIR}/software/ros2/pi"
    for pkg in mascot_base mascot_interfaces mascot_robot mascot_perception mascot_skills mascot_mission; do
        rsync "${RSYNC_OPTS[@]}" "${ROS2_DIR}/src/${pkg}/" "${PI_USER}@${host}:${REMOTE_DIR}/software/ros2/src/${pkg}/"
    done
    rsync "${RSYNC_OPTS[@]}" "${HERE}/" "${PI_USER}@${host}:${REMOTE_DIR}/software/ros2/pi/"

    if [ "$DRY_RUN" -eq 1 ]; then
        echo "[dry-run] skipping remote build/mode/restart"
        return
    fi
    if [ -n "$SET_MODE" ]; then
        "${SSH[@]}" "${PI_USER}@${host}" "sudo sed -i 's/^MODE=.*/MODE=${SET_MODE}/' /etc/mascot/robot.env && grep '^MODE=' /etc/mascot/robot.env"
    fi
    if [ "$DO_BUILD" -eq 1 ]; then
        "${SSH[@]}" "${PI_USER}@${host}" "bash -lc 'set +u; for f in /opt/ros/*/setup.bash; do source \$f; done; cd ~/mascot_ws && rm -rf build/mascot_robot build/mascot_skills build/mascot_perception build/mascot_mission build/mascot_base && colcon build --symlink-install --packages-select mascot_base mascot_interfaces mascot_robot mascot_perception mascot_skills mascot_mission'"
    fi
    if [ "$DO_RESTART" -eq 1 ]; then
        "${SSH[@]}" "${PI_USER}@${host}" "sudo systemctl restart mascot-robot.service && sleep 2 && systemctl --no-pager -n 12 status mascot-robot.service || true"
    fi
}

if [ "$TARGET" = "all" ]; then
    for r in head chest abdomen; do deploy_one "$r"; done
else
    deploy_one "$TARGET"
fi
