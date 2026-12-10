#!/usr/bin/env bash
# Copy every drive_m30.sh run still on the robot's Pi (NO_COPY=1 runs) to ~/tb4/runs/<name>/pi_bag, checksum it,
# then delete it from the Pi (render_m30.sh COPY_ONLY=1, one run at a time). Videos: render_m30.sh <name> later.
#   bash ~/tb4/copy_pending.sh                        over the hotspot (about 20 min per run)
#   PI_IP=192.168.185.3 bash ~/tb4/copy_pending.sh    over Ethernet: NCB cable out of the Pi, Pi eth0 -> Legion enp7s0
#                                                     (nmcli tb-eth up), still on the robot's hotspot for the delete check
source ~/tb4/tb_env.sh || exit 1
set -u
HERE=$(dirname "$(readlink -f "$0")")
export PI_IP=${PI_IP:-10.42.0.1}
ping -c1 -W2 "$PI_IP" >/dev/null || { echo "Pi not reachable at $PI_IP"; exit 1; }
runs=$(ssh -o HostKeyAlias=tb$ROBOT ubuntu@$PI_IP 'cd ~/bags && for d in */; do d=${d%/}; [ -f "$d/metadata.yaml" ] && echo "$d"; done' 2>/dev/null)
todo=""
for n in $runs; do
    [ -d ~/tb4/runs/$n ] && todo="$todo $n" || echo "skip $n: no ~/tb4/runs/$n here (not a run from this machine)"
done
[ -n "$todo" ] || { echo "nothing to copy on tb$ROBOT"; exit 0; }
echo "tb$ROBOT via $PI_IP: copying$todo"
fail=0
for n in $todo; do
    echo "== $n"
    COPY_ONLY=1 M30_X=0 bash "$HERE/render_m30.sh" "$n" || { echo "$n: copy FAILED (rerun resumes it)"; fail=1; }
done
ssh -o HostKeyAlias=tb$ROBOT ubuntu@$PI_IP 'df -h / | tail -1; ls ~/bags' 2>/dev/null
exit $fail
