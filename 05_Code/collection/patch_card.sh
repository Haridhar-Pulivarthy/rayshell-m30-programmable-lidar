#!/usr/bin/env bash
# Set up a freshly flashed TB4 Jazzy card for bot N before its first boot (card in the laptop's slot).
# Usage: sudo bash patch_card.sh N /home/<you>/.ssh/id_ed25519.pub
# Touches only the card, never the shared Create 3 base. Originals kept as *.orig.
set -euo pipefail
N=${1:?usage: sudo bash patch_card.sh <bot number>}
dev=/dev/mmcblk0p2
key=${2:?usage: sudo bash patch_card.sh <bot number> <path to your public SSH key>}
mnt=$(mktemp -d)
umount /dev/mmcblk0p* 2>/dev/null || true
mount $dev "$mnt"
trap 'umount "$mnt"; rmdir "$mnt"' EXIT
r=$mnt
[ -f $r/etc/turtlebot4/system ] || { echo "not a TB4 root filesystem"; exit 1; }
orig() { [ -e "$1.orig" ] || cp -a "$1" "$1.orig"; }

# 1. no unattended upgrades: kernel and packages stay as flashed until the study ends
orig $r/etc/apt/apt.conf.d/20auto-upgrades
printf 'APT::Periodic::Update-Package-Lists "0";\nAPT::Periodic::Unattended-Upgrade "0";\n' \
    > $r/etc/apt/apt.conf.d/20auto-upgrades
for u in apt-daily.timer apt-daily-upgrade.timer unattended-upgrades.service; do
    ln -sf /dev/null $r/etc/systemd/system/$u
done

# 2. DS4 over Bluetooth: bluetoothd rejects HID from a not-yet-bonded pad (tb8, 10-24)
orig $r/etc/bluetooth/input.conf
grep -q '^ClassicBondedOnly=false' $r/etc/bluetooth/input.conf ||
    sed -i 's/^\[General\]$/[General]\nClassicBondedOnly=false/' $r/etc/bluetooth/input.conf

# 3. key SSH from the laptop
install -d -m 700 -o 1000 -g 1003 $r/home/ubuntu/.ssh
grep -qF "$(cat $key)" $r/home/ubuntu/.ssh/authorized_keys 2>/dev/null || cat $key >> $r/home/ubuntu/.ssh/authorized_keys
chown 1000:1003 $r/home/ubuntu/.ssh/authorized_keys
chmod 600 $r/home/ubuntu/.ssh/authorized_keys

# 4. Pi-side discovery server with ID N (the lab numbers servers by bot), same as tb8 by hand
t=$r/etc/turtlebot4
orig $t/discovery.sh
orig $t/setup.bash
printf '#!/bin/bash\nsource /opt/ros/jazzy/setup.bash\nfastdds discovery -i %s -p 11811\n' "$N" > $t/discovery.sh
install -m 755 $t/discovery.sh $r/usr/sbin/discovery
install -m 644 $t/discovery.conf $r/lib/systemd/system/discovery.service
ln -sf /lib/systemd/system/discovery.service $r/etc/systemd/system/multi-user.target.wants/discovery.service
semis=$(printf ';%.0s' $(seq 1 "$N"))
sed -i "s|^export ROS_DISCOVERY_SERVER=.*|export ROS_DISCOVERY_SERVER=\"${semis}127.0.0.1:11811;\"|" $t/setup.bash

# 5. own hotspot name, so the laptop can't join the other robot's "Turtlebot4"
w=$r/etc/netplan/50-wifis.yaml
orig $w   # .yaml.orig: netplan only reads *.yaml
sed -i "s/^\(\s*\)Turtlebot4:$/\1Turtlebot4-$N:/" $w

echo "--- check"
cat $r/etc/apt/apt.conf.d/20auto-upgrades
grep -n ClassicBondedOnly $r/etc/bluetooth/input.conf
tail -c 60 $r/home/ubuntu/.ssh/authorized_keys; echo
cat $r/usr/sbin/discovery
grep ROS_DISCOVERY_SERVER $t/setup.bash
grep -n -A1 "Turtlebot4" $w
ls -l $r/etc/systemd/system/multi-user.target.wants/discovery.service
sync
echo "PATCHED bot $N"
