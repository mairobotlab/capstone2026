#!/bin/bash
# Configure a freshly flashed Ubuntu 22.04 Server (arm64) microSD card boot partition on your PC
# so the Raspberry Pi 4 boots headless directly onto your hotspot/router with SSH, mDNS, I2C,
# Arducam B0176 (OV5647), rotary-encoder, and hardware servo PWM overlays already enabled.
#
# Usage:
#   1. Flash "Ubuntu Server 22.04.5 LTS (64-bit)" onto a microSD card using Raspberry Pi Imager
#      (or: xzcat ubuntu-22.04.5-preinstalled-server-arm64+raspi.img.xz | sudo dd of=/dev/sdX bs=4M status=progress conv=fsync)
#   2. Copy software/ros2/pi/wifi.env.example -> software/ros2/pi/wifi.env and fill in passwords.
#   3. Mount the SD card's boot partition (typically /media/$USER/system-boot) and run:
#        software/ros2/pi/prepare_sd.sh head /media/$USER/system-boot
#   4. Safely eject the SD card, insert into Pi 4, power on, and SSH in:
#        ssh mascot@172.20.10.11    (or: ssh mascot@mascot-head.local)
#
# Options:
#   --user <name>        Linux user to create on Pi (default: mascot)
#   --ssh-key <path>     SSH public key to authorize (default: first of ~/.ssh/id_ed25519.pub, ~/.ssh/id_rsa.pub)
#   --password <plain>   Initial login password (default: mascot; hashed with openssl/python3 if available)
#   --dry-run            Write into target directory even if config.txt is absent (for testing)
set -euo pipefail

usage() {
    echo "usage: prepare_sd.sh <head|chest|abdomen> <boot-mount-dir> [--user mascot] [--ssh-key PATH] [--password PASS] [--dry-run]"
    exit 1
}

[ $# -ge 2 ] || usage
ROBOT=$1; BOOT_DIR=$2; shift 2
case $ROBOT in head|chest|abdomen) ;; *) echo "robot must be head, chest, or abdomen"; exit 1 ;; esac

PI_USER="mascot"
PI_PASS="mascot"
SSH_KEY_FILE=""
DRY_RUN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --user) PI_USER="$2"; shift 2 ;;
        --ssh-key) SSH_KEY_FILE="$2"; shift 2 ;;
        --password) PI_PASS="$2"; shift 2 ;;
        --dry-run) DRY_RUN=1; shift ;;
        *) echo "unknown option: $1"; usage ;;
    esac
done

HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck source=fleet.env
source "$HERE/fleet.env"
WIFI_ENV_FILE="${WIFI_ENV:-$HERE/wifi.env}"
if [ ! -f "$WIFI_ENV_FILE" ]; then
    echo "Missing $WIFI_ENV_FILE! Copy wifi.env.example to wifi.env and set WIFI1_PSK / WIFI2_PSK first." >&2
    exit 1
fi
# shellcheck disable=SC1090
source "$WIFI_ENV_FILE"

if [ "$DRY_RUN" -eq 0 ] && [ ! -f "$BOOT_DIR/config.txt" ]; then
    echo "ERROR: $BOOT_DIR/config.txt not found. Is $BOOT_DIR the mounted Ubuntu system-boot partition?" >&2
    exit 1
fi
mkdir -p "$BOOT_DIR"

if [ -z "$SSH_KEY_FILE" ]; then
    for cand in "$HOME/.ssh/id_ed25519.pub" "$HOME/.ssh/id_rsa.pub"; do
        if [ -f "$cand" ]; then SSH_KEY_FILE="$cand"; break; fi
    done
fi
SSH_PUBKEY=""
if [ -n "$SSH_KEY_FILE" ] && [ -f "$SSH_KEY_FILE" ]; then
    SSH_PUBKEY=$(cat "$SSH_KEY_FILE")
fi

# Hash password (SHA-512 crypt) for cloud-init chpasswd/user passwd
PASS_HASH=""
if command -v openssl >/dev/null 2>&1; then
    PASS_HASH=$(openssl passwd -6 "$PI_PASS")
elif command -v python3 >/dev/null 2>&1; then
    PASS_HASH=$(python3 -c "import crypt, sys; print(crypt.crypt(sys.argv[1], crypt.mksalt(crypt.METHOD_SHA512)))" "$PI_PASS")
fi

ME_VAR="${ROBOT^^}_IP"
ROBOT_IP="${!ME_VAR}"
HOSTNAME="mascot-${ROBOT}"

# 1. network-config (cloud-init -> netplan)
cat > "$BOOT_DIR/network-config" <<EOT
version: 2
ethernets:
  eth0:
    dhcp4: true
    optional: true
wifis:
  wlan0:
    dhcp4: true
    optional: true
    regulatory-domain: "$WIFI_COUNTRY"
    addresses: [${ROBOT_IP}/${NET_PREFIX}]
    access-points:
      "$WIFI1_SSID":
        password: "$WIFI1_PSK"
      "$WIFI2_SSID":
        password: "$WIFI2_PSK"
EOT

# 2. user-data (cloud-init first boot: hostname, user, SSH, mDNS)
{
    cat <<EOT
#cloud-config
hostname: ${HOSTNAME}
manage_etc_hosts: true
timezone: Asia/Seoul
ssh_pwauth: true
package_update: false
packages:
  - avahi-daemon
users:
  - name: ${PI_USER}
    groups: [adm, dialout, cdrom, sudo, audio, video, plugdev, games, users, input, render, netdev, i2c, gpio]
    shell: /bin/bash
    sudo: ALL=(ALL) NOPASSWD:ALL
    lock_passwd: false
EOT
    if [ -n "$PASS_HASH" ]; then
        echo "    passwd: ${PASS_HASH}"
    fi
    if [ -n "$SSH_PUBKEY" ]; then
        echo "    ssh_authorized_keys:"
        echo "      - ${SSH_PUBKEY}"
    fi
    cat <<'EOT'
runcmd:
  - systemctl enable avahi-daemon
  - systemctl start avahi-daemon
EOT
} > "$BOOT_DIR/user-data"

# 3. config.txt (append MASCOT hardware overlays idempotently)
CFG="$BOOT_DIR/config.txt"
touch "$CFG"
if ! grep -q '^# MASCOT' "$CFG"; then
    cat >> "$CFG" <<'EOT'

[all]
# MASCOT (software/ros2/pi/prepare_sd.sh)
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

echo "Prepared SD boot partition at $BOOT_DIR for $ROBOT:"
echo "  Hostname : ${HOSTNAME} (${HOSTNAME}.local)"
echo "  Fixed IP : ${ROBOT_IP}/${NET_PREFIX} (+ DHCP)"
echo "  Wi-Fi    : ${WIFI1_SSID}, ${WIFI2_SSID} (country ${WIFI_COUNTRY})"
echo "  User     : ${PI_USER} (SSH key: ${SSH_KEY_FILE:-none, password login enabled})"
echo "Next: safely eject SD, boot the Pi, then run: software/ros2/pi/setup_pi.sh ${ROBOT}"
