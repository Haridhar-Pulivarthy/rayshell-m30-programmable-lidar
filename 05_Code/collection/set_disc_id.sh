# Run on the Pi as root: bash setid.sh N MAC  -> Pi discovery server ID N (N semicolons before the address)
# Refuses unless this Pi's wlan0 MAC is MAC and the Create 3 base's ros-config asks for server ID N.
set -e
N=$1
want_mac=$(echo "$2" | tr A-F a-f)
mac=$(cat /sys/class/net/wlan0/address)
[ "$mac" = "$want_mac" ] || { echo "REFUSED: this Pi is $mac, expected $want_mac"; exit 1; }
base=$(curl -s -m5 http://192.168.186.2/ros-config | grep -o 'id="fast_discovery_server_value"[^>]*value="[^"]*"' | grep -o 'value="[^"]*"$')
base_id=$(echo "$base" | tr -cd ';' | wc -c)
[ -n "$base" ] && [ "$base_id" = "$N" ] || { echo "REFUSED: base ros-config $base = ID $base_id, asked for $N"; exit 1; }
semis=""
for i in $(seq 1 "$N"); do semis="$semis;"; done
printf '#!/bin/bash\nsource /opt/ros/jazzy/setup.bash\nfastdds discovery -i %s -p 11811\n' "$N" > /tmp/disc.sh
install -m 755 /tmp/disc.sh /usr/sbin/discovery
install -m 755 /tmp/disc.sh /etc/turtlebot4/discovery.sh
cp /etc/turtlebot4/setup.bash /etc/turtlebot4/setup.bash.bak-1124
grep -v '^export ROS_DISCOVERY_SERVER=' /etc/turtlebot4/setup.bash.bak-1124 > /tmp/setup.bash
echo "export ROS_DISCOVERY_SERVER=\"${semis}127.0.0.1:11811;\"" >> /tmp/setup.bash
install -m 644 /tmp/setup.bash /etc/turtlebot4/setup.bash
systemctl restart discovery
sleep 2
systemctl restart turtlebot4
echo "OK on $mac (base $base)"
grep -v '^#' /usr/sbin/discovery
grep DISCOVERY /etc/turtlebot4/setup.bash | sort -u
systemctl is-active discovery turtlebot4
