#!/bin/bash
# Provision one robot's Raspberry Pi 4 (Ubuntu 22.04 Server, arm64), from a checkout of this repository on the Pi:
#
#   software/ros2/pi/setup_pi.sh head                  # full install & build (then reboot)
#   software/ros2/pi/setup_pi.sh head --bench          # full install, default boot service to LiDAR+Camera bench mode
#   software/ros2/pi/setup_pi.sh head --net            # rewrite network, chrony, CycloneDDS, /etc/mascot/robot.env only
#   software/ros2/pi/setup_pi.sh chest --identity      # after cloning a master SD card: switch hostname, SSH keys, IP, chrony, ROBOT=chest
#
# Installs apt ROS 2 Humble, camera_ros, CycloneDDS, lgpio, chrony, avahi-daemon (mDNS), and OpenCV with
# cv2.aruco.ArucoDetector (pip, 4.8-4.10: apt's 4.5.4 lacks it); configures udev (/dev/rplidar), Arducam B0176
# (OV5647 + i2c_vc), kernel rotary encoders, and hardware servo PWM; builds the robot packages and sllidar_ros2
# in ~/mascot_ws; enables mascot-robot.service.
set -euo pipefail

ROBOT=${1:?usage: setup_pi.sh <head|chest|abdomen> [--bench|--net|--identity]}
case $ROBOT in head|chest|abdomen) ;; *) echo "robot: head, chest or abdomen"; exit 1 ;; esac
FLAG="${2:-}"
BOOT_MODE="mission"
if [ "$FLAG" = "--bench" ]; then
    BOOT_MODE="bench"
fi

HERE=$(cd "$(dirname "$0")" && pwd)
SRC=$(cd "$HERE/../src" && pwd)
WS=$HOME/mascot_ws
# shellcheck source=fleet.env
source "$HERE/fleet.env"
if [ ! -f "$HERE/wifi.env" ]; then
    echo "Missing $HERE/wifi.env! Copy wifi.env.example to wifi.env and set WIFI1_PSK / WIFI2_PSK." >&2
    exit 1
fi
# shellcheck source=wifi.env
source "$HERE/wifi.env"

net() {
    sudo mkdir -p /etc/mascot
    sed -e "s/@LAPTOP_IP@/$LAPTOP_IP/" -e "s/@HEAD_IP@/$HEAD_IP/" -e "s/@CHEST_IP@/$CHEST_IP/" -e "s/@ABDOMEN_IP@/$ABDOMEN_IP/" \
        "$HERE/cyclonedds.xml.in" | sudo tee /etc/mascot/cyclonedds.xml >/dev/null
    sudo tee /etc/mascot/robot.env >/dev/null <<EOT
ROBOT=$ROBOT
MODE=$BOOT_MODE
M2=false
PLANNED=auto
SETS=0
MISSION_ON=head
WEB=true
WEB_PORT=8080
ROS_DOMAIN_ID=$ROS_DOMAIN_ID
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=file:///etc/mascot/cyclonedds.xml
EOT
    if [ "$ROBOT" = head ]; then                    # HEAD keeps the train's time: the robots need no laptop
        sudo tee /etc/chrony/chrony.conf >/dev/null <<EOT
# HEAD serves the train's clock to CHEST, ABDOMEN and the laptop (an internet pool too, when there is one)
pool ntp.ubuntu.com iburst maxsources 2
local stratum 8
allow ${HEAD_IP%.*}.0/24
makestep 0.1 -1
driftfile /var/lib/chrony/chrony.drift
rtcsync
EOT
    else
        sudo tee /etc/chrony/chrony.conf >/dev/null <<EOT
# HEAD's clock is the train's: this robot steps to it when more than 0.1 s off
server $HEAD_IP iburst minpoll 0 maxpoll 4 prefer
makestep 0.1 -1
driftfile /var/lib/chrony/chrony.drift
rtcsync
EOT
    fi
    sudo systemctl restart chrony || true
    ME=${ROBOT^^}_IP
    sudo tee /etc/netplan/60-mascot.yaml >/dev/null <<EOT
network:
  version: 2
  wifis:
    wlan0:
      dhcp4: true
      optional: true
      regulatory-domain: "$WIFI_COUNTRY"
      addresses: [${!ME}/$NET_PREFIX]     # second, fixed address: DDS finds the robots here on any of these networks
      access-points:
        "$WIFI1_SSID": {password: "$WIFI1_PSK"}
        "$WIFI2_SSID": {password: "$WIFI2_PSK"}
EOT
    sudo chmod 600 /etc/netplan/60-mascot.yaml
    # The country (5 GHz channels; without it a 5 GHz hotspot may stay invisible) and no Wi-Fi power saving (on by
    # default on the Pi: replies held back 100-300 ms, which the train agents read as a late member)
    sudo tee /etc/systemd/system/mascot-wifi.service >/dev/null <<EOT
[Unit]
Description=MASCOT Wi-Fi: country $WIFI_COUNTRY, power saving off
After=sys-subsystem-net-devices-wlan0.device
BindsTo=sys-subsystem-net-devices-wlan0.device

[Service]
Type=oneshot
ExecStart=/usr/sbin/iw reg set $WIFI_COUNTRY
ExecStart=/usr/sbin/iw dev wlan0 set power_save off

[Install]
WantedBy=multi-user.target
EOT
    sudo systemctl daemon-reload
    sudo systemctl enable mascot-wifi.service
    echo "network written: $ROBOT at ${!ME} (plus DHCP), MODE=$BOOT_MODE; time from HEAD ($HEAD_IP); reboot (or 'sudo netplan apply')"
}

identity() {
    # Run once on a cloned SD card (e.g. cloned from HEAD -> CHEST or ABDOMEN) to give it a unique identity.
    local HOST="mascot-${ROBOT}"
    sudo hostnamectl set-hostname "$HOST"
    if grep -q '^127\.0\.1\.1' /etc/hosts; then
        sudo sed -i "s/^127\.0\.1\.1.*/127.0.1.1\t$HOST/" /etc/hosts
    else
        echo -e "127.0.1.1\t$HOST" | sudo tee -a /etc/hosts >/dev/null
    fi
    sudo rm -f /etc/ssh/ssh_host_*
    sudo dpkg-reconfigure -f noninteractive openssh-server || sudo ssh-keygen -A
    sudo systemctl restart avahi-daemon || true
    net
    echo "identity updated to $HOST (SSH host keys regenerated). Reboot now."
}

if [ "$FLAG" = "--net" ]; then net; exit 0; fi
if [ "$FLAG" = "--identity" ]; then identity; exit 0; fi

# ROS 2 Humble and the drivers
sudo apt-get update
sudo apt-get install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository -y universe
if [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null
    sudo apt-get update
fi
sudo apt-get install -y ros-humble-ros-base ros-humble-camera-ros ros-humble-rmw-cyclonedds-cpp \
    python3-lgpio python3-smbus i2c-tools v4l-utils avahi-daemon \
    python3-colcon-common-extensions python3-pip python3-numpy python3-scipy python3-yaml chrony iw git
sudo systemctl enable --now avahi-daemon || true

pip3 install --user "opencv-contrib-python-headless>=4.8,<4.11"
python3 -c "import cv2; assert hasattr(cv2.aruco, 'ArucoDetector'), cv2.__version__; print('OpenCV', cv2.__version__, 'has ArucoDetector')"

# Stable udev symlink /dev/rplidar for SLAMTEC RPLIDAR C1 USB adapter (Silicon Labs CP210x 10c4:ea60)
sudo tee /etc/udev/rules.d/99-rplidar.rules >/dev/null <<'EOT'
KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0666", GROUP:="dialout", SYMLINK+="rplidar"
EOT
sudo udevadm control --reload-rules && sudo udevadm trigger || true

# The Pi's buses and timing hardware:
# - I2C arm (IMU, ADS1115) + I2C vc (Arducam B0176 VCM focus on /dev/i2c-10)
# - OV5647 camera overlay (camera_auto_detect=0 avoids Ubuntu 22.04 auto-probe conflicts with dtoverlay=ov5647)
# - Kernel rotary-encoder overlays (left A 16 B 26, right A 5 B 6)
# - Hardware servo PWM on GPIO 12/13 (audio off)
CFG=/boot/firmware/config.txt
if ! grep -q '^# MASCOT' "$CFG"; then
    sudo tee -a "$CFG" >/dev/null <<'EOT'

[all]
# MASCOT (software/ros2/pi/setup_pi.sh)
dtparam=i2c_arm=on
dtparam=i2c_vc=on
camera_auto_detect=0
dtoverlay=ov5647
dtoverlay=vc4-kms-v3d
dtparam=audio=off
dtoverlay=rotary-encoder,pin_a=16,pin_b=26,relative_axis=off,rollover=on,steps=1073741824
dtoverlay=rotary-encoder,pin_a=5,pin_b=6,relative_axis=off,rollover=on,steps=1073741824
gpio=5,6,16,26=ip,pu
dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4
EOT
fi
for g in dialout i2c video gpio input render; do getent group $g >/dev/null && sudo usermod -aG $g "$USER"; done

# The servo channels exported at boot with their 20 ms period, writable by dialout (robot_driver sets the pulse)
sudo tee /usr/local/sbin/mascot-pwm >/dev/null <<'EOT'
#!/bin/sh
for i in $(seq 50); do
    for c in /sys/class/pwm/pwmchip*; do
        case $(readlink -f "$c/device") in *fe20c000.pwm) ;; *) continue ;; esac
        for n in 0 1; do
            [ -d "$c/pwm$n" ] || echo $n > "$c/export"
            echo 20000000 > "$c/pwm$n/period"
            chgrp dialout "$c/pwm$n/duty_cycle" "$c/pwm$n/enable"
            chmod g+w "$c/pwm$n/duty_cycle" "$c/pwm$n/enable"
        done
        exit 0
    done
    sleep 0.2
done
echo "no PWM block at fe20c000 (dtoverlay=pwm-2chan in config.txt?)" >&2
exit 1
EOT
sudo chmod 755 /usr/local/sbin/mascot-pwm
sudo tee /etc/systemd/system/mascot-pwm.service >/dev/null <<'EOT'
[Unit]
Description=MASCOT servo PWM channels (GPIO 12, 13)
Before=mascot-robot.service

[Service]
Type=oneshot
ExecStart=/usr/local/sbin/mascot-pwm

[Install]
WantedBy=multi-user.target
EOT
sudo systemctl enable mascot-pwm.service

# The workspace: the robot's packages (HEAD runs the mission itself; the simulator stays on the development PC) and sllidar_ros2
mkdir -p "$WS/src"
for p in mascot_base mascot_interfaces mascot_robot mascot_perception mascot_skills mascot_mission; do ln -sfn "$SRC/$p" "$WS/src/$p"; done
[ -d "$WS/src/sllidar_ros2" ] || git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git "$WS/src/sllidar_ros2"
(set +u; source /opt/ros/humble/setup.bash && cd "$WS" && colcon build --symlink-install)

# Set hostname to mascot-<robot>
HOST="mascot-${ROBOT}"
sudo hostnamectl set-hostname "$HOST" || true
net
grep -q 'mascot/robot.env' ~/.bashrc || \
    echo 'set -a; . /etc/mascot/robot.env; set +a; source /opt/ros/humble/setup.bash; source ~/mascot_ws/install/setup.bash' >> ~/.bashrc

sed -e "s#@USER@#$USER#" -e "s#@WS@#$WS#" "$HERE/mascot-robot.service" | sudo tee /etc/systemd/system/mascot-robot.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable mascot-robot.service
echo "done. Reboot; then open http://${!ME}:8080 (or http://${HOST}.local:8080) and run: ros2 run mascot_robot sensor_test --robot $ROBOT"
