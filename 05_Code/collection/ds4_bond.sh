#!/usr/bin/env bash
# Pair + bond the DS4 with a NoInputNoOutput agent so bluez stores a link key (reconnects then work on PS press).
# Pairs the first "Wireless Controller" in pairing mode (each robot has its own DS4).
MAC=
LOG=/tmp/ds4_bond.log
: >"$LOG"
coproc BT { stdbuf -oL bluetoothctl --agent NoInputNoOutput 2>&1; }
send() { echo "$1" >&"${BT[1]}"; echo ">> $1" >>"$LOG"; }
send "default-agent"
sleep 2
send "scan on"
end=$((SECONDS + 120)); state=scan
while [ $SECONDS -lt $end ] && read -r -t 2 line <&"${BT[0]}" || [ $SECONDS -lt $end ]; do
    line=$(printf '%s' "${line:-}" | sed 's/\x1b\[[0-9;]*m//g')     # strip bluetoothctl colours
    [ -n "$line" ] && echo "$line" >>"$LOG"
    case "$state:${line:-}" in
        scan:*"NEW] Device "*" Wireless Controller"*) MAC=$(grep -o -E "([0-9A-F]{2}:){5}[0-9A-F]{2}" <<<"$line" | head -1); echo "found $MAC" >>"$LOG"; send "pair $MAC"; state=pair ;;
        pair:*"not available"*) state=scan ;;
        pair:*"Pairing successful"*) send "trust $MAC"; sleep 1; send "connect $MAC"; state=conn ;;
        conn:*"Failed to connect"*) sleep 2; send "connect $MAC" ;;
        pair:*"Failed to pair"*) send "pair $MAC" ;;
        conn:*"Connection successful"*) send "scan off"; sleep 2; send "info $MAC"; sleep 2; state=done ;;
    esac
    line=
    [ $state = done ] && break
done
send "quit"
sleep 1
grep -E "Paired|Bonded|Connected|Pairing|Failed|successful" "$LOG" | tail -12
ls /dev/input
