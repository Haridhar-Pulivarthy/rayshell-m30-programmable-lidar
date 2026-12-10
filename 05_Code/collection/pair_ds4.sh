#!/usr/bin/env bash
# Pair + bond the DS4 with the robot whose hotspot the laptop is on (once per SD card; afterwards
# one PS press reconnects it, even after reboots). tb1 paired this way 2026-10-30.
#   bash ~/tb4/pair_ds4.sh      then hold Share + PS until the light double-flashes
HERE=$(dirname "$(readlink -f "$0")")
source ~/tb4/tb_env.sh || exit 1
scp -q -o HostKeyAlias=tb$ROBOT "$HERE/ds4_bond.sh" ubuntu@10.42.0.1:/tmp/ds4_bond.sh || { echo "tb$ROBOT not reachable"; exit 1; }
echo "tb$ROBOT: hold Share + PS now (listening 2 min)..."
pi bash /tmp/ds4_bond.sh 2>/dev/null
