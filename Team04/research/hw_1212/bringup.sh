#!/bin/bash
# Power-on bring-up of the real H/C/A on the home LAN (DHCP), in order:
#   bringup.sh find      mDNS name (else ping sweep + reverse mDNS) -> hosts.env (HEAD/CHEST/ABDOMEN addresses)
#   bringup.sh survey    power (throttled), clock, ROS distro, lidar/i2c, service errors per robot
#   bringup.sh pull      before overwriting: each Pi's code + robot.env into pi_snapshot/<robot>/ (a backup), and the
#                        files that differ from this repo (a change made on a Pi by hand would otherwise be lost)
#   bringup.sh config    robot.env for the skill trials (MODE=mission, SETS=0, MISSION_ON=chest; H: no lidar, proxy on)
#   bringup.sh deploy    deploy_pi.sh --build on all three at once (logs deploy_<robot>.log), reinstall the service, restart
#   bringup.sh check     preflight from C (Jazzy) over all three: cross-distro topics, rates, clocks, ready
# Password login (no ssh key on the Pis yet): SSHPASS=mascot in the environment.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PI=$(cd "$HERE/../../software/ros2/pi" && pwd)
export SSHPASS=${SSHPASS:-mascot}
export SSH_BIND=${SSH_BIND:-192.168.0.10}
SSH=(sshpass -e ssh ${SSH_BIND:+-b "$SSH_BIND"} -o PubkeyAuthentication=no -o ConnectTimeout=6 -o StrictHostKeyChecking=accept-new)
on() { local h=$1; shift; "${SSH[@]}" "mascot@$h" "$@" 2>&1 | grep -v setlocale; }
ros() { local h=$1; shift; on "$h" "bash -lc 'set +u; set -a; . /etc/mascot/robot.env; set +a; for f in /opt/ros/*/setup.bash; do . \$f; done; . ~/mascot_ws/install/setup.bash; $*'"; }
load_hosts() { [ -f "$HERE/hosts.env" ] || { echo "run: $0 find"; exit 1; }; . "$HERE/hosts.env"; }

case ${1:-} in
find)
    for i in $(seq 2 254); do (timeout 1 ping -c1 -W1 192.168.0.$i >/dev/null 2>&1 &); done; sleep 2
    : > "$HERE/hosts.env"
    for r in head chest abdomen; do        # its name by mDNS, else the swept neighbour whose address resolves to it
        a=$(timeout 3 avahi-resolve -4 -n "mascot-$r.local" 2>/dev/null | awk '{print $2}')
        [ -n "$a" ] || for n in $(ip neigh | grep -v FAILED | awk '/192\.168\.0\./{print $1}' | sort -u); do
            [ "$(timeout 2 avahi-resolve -a "$n" 2>/dev/null | awk '{print $2}')" = "mascot-$r.local" ] && { a=$n; break; }
        done
        if [ -n "$a" ]; then echo "${r^^}=$a" >> "$HERE/hosts.env"; else echo "MISSING ${r^^} (powered? on this Wi-Fi?)"; fi
    done
    cat "$HERE/hosts.env" ;;
survey)
    load_hosts; for r in HEAD CHEST ABDOMEN; do echo "=== $r ${!r:-?}"; [ -n "${!r:-}" ] && "${SSH[@]}" "mascot@${!r}" 'bash -s' < "$HERE/survey.sh" 2>&1 | grep -v setlocale; done ;;
pull)
    load_hosts
    RS=(rsync -a --exclude __pycache__ --exclude wifi.env -e "${SSH[*]}")
    for r in head chest abdomen; do
        v=${r^^}; h=${!v:-}; [ -n "$h" ] || continue; d="$HERE/pi_snapshot/$r"; mkdir -p "$d/src"
        for p in mascot_base mascot_interfaces mascot_robot mascot_perception mascot_skills mascot_mission; do
            "${RS[@]}" "mascot@$h:MASCOT/software/ros2/src/$p" "$d/src/"
        done
        "${RS[@]}" "mascot@$h:MASCOT/software/ros2/pi" "$d/"; "${RS[@]}" "mascot@$h:/etc/mascot/robot.env" "$d/"
        echo "=== $r ($h): differs from the repo (deploy overwrites these; the Pi's copy stays in $d)"
        diff -rq --exclude __pycache__ --exclude wifi.env --exclude laptop.env --exclude cyclonedds.xml "$d/src" "$PI/../src" | grep -v -E "^Only in $PI/../src: "
        diff -rq --exclude wifi.env --exclude laptop.env --exclude cyclonedds.xml "$d/pi" "$PI"
    done ;;
config)
    load_hosts
    set_env() {   # set_env <ip> KEY=VAL ...: replace or append each key in /etc/mascot/robot.env
        local h=$1; shift; local cmd="" S="echo mascot | sudo -S -p ''"
        for kv in "$@"; do k=${kv%%=*}
            cmd+="if grep -q '^$k=' /etc/mascot/robot.env; then $S sed -i 's|^$k=.*|$kv|' /etc/mascot/robot.env; "
            cmd+="else $S bash -c \"echo $kv >> /etc/mascot/robot.env\"; fi; "
        done
        on "$h" "$cmd grep -E '^(ROBOT|MODE|SETS|MISSION_ON|LIDAR|LIDAR_PROXY|LIDAR_PROXY_SOURCES|LIDAR_PROXY_DX|IMU|NO_IMU|HOOK_POT|ROS_DISTRO)=' /etc/mascot/robot.env | tr '\n' ' '; echo"
    }
    common=(MODE=mission SETS=0 MISSION_ON=chest HOOK_POT=false NO_IMU=chest)
    echo "HEAD:";    set_env "$HEAD" "${common[@]}" LIDAR=false LIDAR_PROXY=true ROS_DISTRO=humble
    echo "CHEST:";   set_env "$CHEST" "${common[@]}" ROS_DISTRO=jazzy
    echo "ABDOMEN:"; set_env "$ABDOMEN" "${common[@]}" ROS_DISTRO=humble ;;
deploy)
    load_hosts
    for r in head chest abdomen; do (       # the three at once (a Pi 4 build takes minutes); the service restarts only on a good build
        v=${r^^}; h=${!v}; log="$HERE/deploy_$r.log"
        { "$PI/deploy_pi.sh" "$r" --host "$h" --build &&
          on "$h" "sed -e 's#@USER@#mascot#' -e 's#@WS@#/home/mascot/mascot_ws#' ~/MASCOT/software/ros2/pi/mascot-robot.service > /tmp/mascot-robot.service && echo mascot | sudo -S -p '' cp /tmp/mascot-robot.service /etc/systemd/system/mascot-robot.service && echo mascot | sudo -S -p '' systemctl daemon-reload && echo mascot | sudo -S -p '' systemctl restart mascot-robot.service; sleep 3; echo $r service \$(systemctl is-active mascot-robot.service)"
        } > "$log" 2>&1 || echo "$r: DEPLOY FAILED (service not restarted), see $log"
        echo "$r: $(grep -E '^Summary' "$log" | tail -1) | $(tail -1 "$log")"
    ) & done; wait ;;
check)
    load_hosts
    echo "(stand still: drivers take the gyro bias for 1 s after a restart)"
    ros "$CHEST" "timeout 40 ros2 run mascot_mission preflight --ros-args -p require_hook_pot:=false -p no_imu:=chest -p listen_s:=8.0" ;;
*) sed -n 2,9p "$0" ;;
esac
