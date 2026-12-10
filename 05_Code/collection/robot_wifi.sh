#!/usr/bin/env bash
# Once per laptop: the robots' hotspots (5 GHz) go on ANY USB Wi-Fi dongle (interface names wlx*), never on the
# internal card, so the internal card keeps the internet. Profiles match wlx*, not one dongle's name, so any of
# our dongles works in any port. Run it in a terminal on the laptop itself (NetworkManager refuses these changes over SSH).
#   bash ~/tb4/robot_wifi.sh
# Since 11-24: Turtlebot4-1 = card 1 in bot 1, Turtlebot4-7 = the card formerly named Turtlebot4-5, in bot 7, Turtlebot4-8 = tb8.
# The hotspot password and the SSH password are the stock defaults (TurtleBot 4 user manual). They differ only in
# the capital letter: mixing them
# up gives 4WAY_HANDSHAKE_TIMEOUT in journalctl and the connection spins forever.
set -euo pipefail
pw=""
for n in 1 7 8; do
    # drop every saved profile for this SSID: a Wi-Fi-menu profile is pinned to one dongle and may hold a wrong password
    nmcli -t -f UUID,TYPE con show | while IFS=: read -r uuid type; do
        [ "$type" = 802-11-wireless ] || continue
        if [ "$(nmcli -g 802-11-wireless.ssid con show "$uuid")" = "Turtlebot4-$n" ]; then nmcli con delete "$uuid" >/dev/null; fi
    done
    read -rsp "Turtlebot4-$n hotspot password (Enter = same as the last one): " p; echo
    pw=${p:-$pw}
    # never-default: the robot has no internet, so it must not take the default route
    nmcli con add type wifi con-name tb$n-ap ssid Turtlebot4-$n match.interface-name 'wlx*' \
        wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$pw" \
        ipv4.never-default yes ipv6.never-default yes connection.autoconnect yes >/dev/null
    echo "tb$n-ap: Turtlebot4-$n on any USB dongle"
done
echo "Plug a dongle in: it joins whichever robot is on. Switch with  nmcli con up tb1-ap  (or tb7-ap, tb8-ap)"
