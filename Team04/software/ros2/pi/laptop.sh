#!/bin/bash
# The laptop's side of the demo network. It only watches and sends the operator's Start and Stop: the mission runs on
# the robots (HEAD's Pi), which need no laptop.
#
#   software/ros2/pi/laptop.sh            # once (sudo: chrony follows HEAD's clock)
#   source software/ros2/pi/laptop.env    # in every shell that runs preflight, RViz or the Start/Stop commands
#
# fleet.env holds the addresses; the same DDS profile as the robots (unicast discovery among the four machines).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck source=fleet.env
source "$HERE/fleet.env"
sed -e "s/@LAPTOP_IP@/$LAPTOP_IP/" -e "s/@HEAD_IP@/$HEAD_IP/" -e "s/@CHEST_IP@/$CHEST_IP/" -e "s/@ABDOMEN_IP@/$ABDOMEN_IP/" \
    "$HERE/cyclonedds.xml.in" > "$HERE/cyclonedds.xml"
cat > "$HERE/laptop.env" <<EOT
export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HERE/cyclonedds.xml
EOT
for ssid in "$WIFI1_SSID" "$WIFI2_SSID"; do       # the laptop's fixed second address on the demo's Wi-Fi (DHCP stays)
    nmcli connection modify "$ssid" ipv4.addresses "$LAPTOP_IP/$NET_PREFIX" 2>/dev/null \
        && echo "$ssid: $LAPTOP_IP added" || echo "$ssid: join it once, then run this again (or add $LAPTOP_IP/$NET_PREFIX by hand)"
done
sudo apt-get install -y chrony
sudo tee /etc/chrony/conf.d/mascot.conf >/dev/null <<EOT
# The laptop follows HEAD's clock (the train's time), so what it shows is stamped as the robots stamp it
server $HEAD_IP iburst minpoll 0 maxpoll 4 prefer
EOT
sudo systemctl restart chrony
echo "chrony follows HEAD ($HEAD_IP); now: source $HERE/laptop.env"
