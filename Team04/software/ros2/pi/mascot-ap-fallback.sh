#!/bin/bash
set -euo pipefail
for i in $(seq 1 25); do
    if iw dev wlan0 link 2>/dev/null | grep -q "Connected to"; then
        echo "mascot-ap-fallback: wlan0 connected to existing Wi-Fi; staying in client mode."
        exit 0
    fi
    sleep 1
done
echo "mascot-ap-fallback: no Wi-Fi after 25s; starting MASCOT-AP (172.20.10.12/28)..."
systemctl stop netplan-wpa-wlan0.service 2>/dev/null || true
pkill -f "wpa_supplicant.*wlan0" 2>/dev/null || true
sleep 1
ip link set wlan0 up
ip addr replace 172.20.10.12/28 dev wlan0
dnsmasq --conf-file=/etc/mascot/dnsmasq-ap.conf --pid-file=/run/mascot-dnsmasq.pid
hostapd -B -P /run/mascot-hostapd.pid /etc/mascot/hostapd.conf
echo "mascot-ap-fallback: MASCOT-AP active on 172.20.10.12"
