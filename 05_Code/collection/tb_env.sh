# ROS env for the TurtleBot 4 whose hotspot this laptop is on: SSID Turtlebot4-N = bot N (our cards only;
# plain Turtlebot4 is a stock card, e.g. the other class's).
# Sets ROBOT; set it yourself first (ROBOT=5 bash drive.sh ...) to skip the detection.
# The Pi runs the Fast DDS discovery server with ID = bot number (the lab numbers servers by bot).
source /opt/ros/jazzy/setup.bash
if [ -z "${ROBOT:-}" ]; then
    ssid=$(nmcli -t -f ACTIVE,SSID dev wifi 2>/dev/null | grep -m1 '^yes:Turtlebot4' | cut -d: -f2)
    case "$ssid" in
        Turtlebot4-*) ROBOT=${ssid#Turtlebot4-} ;;
        *) echo "not on a robot hotspot (Turtlebot4-1 = tb1, Turtlebot4-7 = tb7, Turtlebot4-8 = tb8): join it in the Wi-Fi menu"; return 1 ;;
    esac
fi
export ROBOT
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
# except bot 7: its base points at server ID 0, so whichever card is in bot 7 runs ID 0
# 12-02: the tb7 card (hotspot Turtlebot4-7) is in TB1's body, whose base points at ID 1; the card's Pi was switched to
# ID 1 (/usr/sbin/discovery, /etc/turtlebot4/{discovery.sh,setup.bash}; originals *.bak-1202). Back in bot 7: restore
# those and set 7) DISC_ID=0 here again.
case "$ROBOT" in 7) DISC_ID=1 ;; *) DISC_ID=$ROBOT ;; esac   # 12-09 evening: card in TB1 (Pi wlan0 d8:3a:dd:b8:72:2e) = ID 1; 12-09 morning body 79:4e wanted 8, 12-03 body 7a:cf wanted 0; TB8 = 8, TB1 = 1
export ROS_DISCOVERY_SERVER="$(for i in $(seq 1 "$DISC_ID"); do printf ';'; done)10.42.0.1:11811;"
# super client only for interactive terminals (like the robot setup): super-client nodes
# made the Pi discovery server run at 86% CPU and stutter teleop
[ -t 0 ] && export ROS_SUPER_CLIENT=True || export ROS_SUPER_CLIENT=False
# laptop advertises only its hotspot address: with eduroam + Tailscale + Docker bridges also advertised,
# the Pi's data never arrived (discovery worked, laptop -> Pi worked; 11-23 on bot 7)
hot=$(ip -4 -o addr show | grep -o '10\.42\.0\.[0-9]*/' | head -1 | tr -d /)
[ -n "$hot" ] || { echo "no 10.42.0.x address: is the hotspot connection up?"; return 1; }
export FASTRTPS_DEFAULT_PROFILES_FILE=${XDG_RUNTIME_DIR:-/tmp}/tb_fastdds.xml
cat > "$FASTRTPS_DEFAULT_PROFILES_FILE" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"><profiles>
  <transport_descriptors><transport_descriptor><transport_id>hotspot</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>$hot</address></interfaceWhiteList></transport_descriptor></transport_descriptors>
  <participant profile_name="hotspot_only" is_default_profile="true"><rtps>
    <userTransports><transport_id>hotspot</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports></rtps></participant>
</profiles></dds>
EOF
# every robot is 10.42.0.1: keep each one's host key under its own name, or ssh refuses the second robot
pi() { ssh -o ControlMaster=auto -o ControlPath=~/.ssh/cm-tb$ROBOT-%r@%h -o ControlPersist=30m -o HostKeyAlias=tb$ROBOT -o StrictHostKeyChecking=accept-new -o ConnectTimeout=5 ubuntu@10.42.0.1 "$@"; }
