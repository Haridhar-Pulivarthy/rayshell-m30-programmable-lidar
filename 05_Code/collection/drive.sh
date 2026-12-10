#!/usr/bin/env bash
# One teleop run on the robot whose hotspot the laptop is on (tb_env.sh): SLAM + bag on the laptop, then map save and a drift summary.
#   bash ~/tb4/drive.sh run1        (robot undocked, sitting on the X)
# Press Enter (or Ctrl-C) once, back on the X, to stop. Everything lands in ~/tb4/runs/<name>/.
# SLAM = turtlebot4's slam_toolbox by default. SLAM=rtab bash drive.sh <name> runs RTAB-Map on /scan (stock_rtab.yaml): not the
# default yet, 11-24 replays of 15 drives: better than slam_toolbox on 8, much worse on 2 (replay_1124/stock).
source ~/tb4/tb_env.sh || exit 1
: "${PI_PASS:?set PI_PASS to the robot's sudo password (SETUP.md)}"   # before set -u: the ROS setup files use unset variables
echo "Robot: tb$ROBOT"
set -u
NAME=${1:?usage: drive.sh <run name>}
DIR=~/tb4/runs/$NAME
HERE=$(dirname "$(readlink -f "$0")")
SLAM_KIND=${SLAM:-toolbox}
[ "$SLAM_KIND" = rtab ] && ! ros2 pkg prefix rtabmap_slam >/dev/null 2>&1 && {
    echo "RTAB-Map not installed: sudo apt install ros-jazzy-rtabmap-ros (or drop SLAM=rtab)"; exit 1; }
TOPICS=(/scan /odom /tf /tf_static /map /battery_state /cmd_vel /imu
        /oakd/rgb/preview/image_raw/compressed /oakd/rgb/preview/camera_info)

# /pose comes from slam_toolbox only; RTAB-Map has none and a missing topic kept GO from ever firing (tb7, 11-24)
[ "$SLAM_KIND" = toolbox ] && TOPICS+=(/pose)
# DEPTH=1: OAK-D stereo depth on for this run (oakd_depth.sh), recorded on the Pi card in ~/bags/<name> (~0.35 GB/min;
# the hotspot can't carry raw depth), copied into runs/<name>/pi_bag after stop. For the stock 3D map + avoidance (11-24).
DEPTH=${DEPTH:-0}
D=/depth/oakd; PI_TOPICS="$D/stereo/image_raw $D/stereo/camera_info $D/rgb/image_raw/compressed $D/rgb/camera_info /scan /odom /tf /tf_static"
[ -e "$DIR" ] && { echo "$DIR exists; pick another name"; exit 1; }
[ "$DEPTH" = 1 ] && pgrep -f 'rsync .*10\.42\.0\.1:bags/' >/dev/null && {
    echo "last run's Pi bag is still copying: wait for 'copy done' in ~/tb4/runs/<last run>/copy.log"; exit 1; }
ping -c1 -W2 10.42.0.1 >/dev/null || { echo "tb$ROBOT not reachable: still booting? wait for 10.42.0.1 on its display"; exit 1; }
# the Pi clock resets to July 2025 after a reboot, and SLAM drops scans with bad stamps: set it from the laptop
# (time sent over the open connection, so the SSH handshake doesn't add to it), then let the base's ntpd follow
offset() { python3 -c "import sys,time; print(abs(float(sys.argv[1]) - time.time()))" "$(pi date +%s.%N 2>/dev/null)"; }
off=$(offset)
if python3 -c "import sys; sys.exit(float(sys.argv[1]) < 0.5)" "$off"; then
    echo "Pi clock off by ${off} s (robot rebooted?): setting it"
    (sleep 3; date +%s.%N) | pi "read t; echo '$PI_PASS' | sudo -S -p '' date -s @\$t >/dev/null; curl -s -X POST http://192.168.186.2/api/restart-ntpd -o /dev/null" 2>/dev/null
    off=$(offset)
    python3 -c "import sys; sys.exit(float(sys.argv[1]) > 0.5)" "$off" || { echo "Pi clock still ${off} s off: see SETUP.md, Sections 1 and 4"; exit 1; }
fi
# gamepad: paired to the laptop (laptop_teleop.sh, started below) or to the Pi (its own joy_linux on /dev/input/js0)
pad() { compgen -G '/dev/input/js*' >/dev/null || pi test -e /dev/input/js0 2>/dev/null; }
if ! pad; then
    echo "Controller not connected: press PS once"
    until pad; do sleep 2; done
fi
echo "Controller connected"

# odom (and so the map) starts at 0 on the X every run: the Create 3 keeps odom across runs (run2 began at 5.6, 0.2 m),
# and a later run can only localize in an earlier run's map if both start from the same origin. Before the bag and
# SLAM, so neither sees the jump. On the Pi: it has irobot_create_msgs, laptops may not.
if RESET_LOG=$(pi "source /etc/turtlebot4/setup.bash; timeout 20 ros2 service call /reset_pose irobot_create_msgs/srv/ResetPose '{}'" 2>&1); then
    echo "odom reset to 0 on the X"
else
    echo "odom reset FAILED (reset_pose.log in the run folder): map origin won't be the X"
fi

mkdir -p "$DIR"
echo "$RESET_LOG" >"$DIR/reset_pose.log"
if [ "$DEPTH" = 1 ]; then
    scp -q -o HostKeyAlias=tb$ROBOT -o ConnectTimeout=5 "$HERE/oakd_depth.sh" "$HERE/oakd_depth.yaml" ubuntu@10.42.0.1: || { echo "copy to the Pi failed"; exit 1; }
    pi bash oakd_depth.sh on 2>&1 | tee "$DIR/oakd_on.log"
    grep -qE 'depth [0-9]' "$DIR/oakd_on.log" || { echo "no OAK-D depth: camera back to stock, run aborted"; pi bash oakd_depth.sh off; exit 1; }
    pi "mkdir -p ~/bags; source /etc/turtlebot4/setup.bash; ROS_SUPER_CLIENT=True nohup setsid ros2 bag record -s mcap -o ~/bags/$NAME $PI_TOPICS \
        >~/bags/${NAME}_bag.log 2>&1 </dev/null &"
    echo "Pi: depth bag started"
fi
# children get their own session so Ctrl-C reaches only this script, which stops them in order.
# A script's background jobs start with SIGINT ignored; restore it so they can be stopped cleanly.
SIGINT=(python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])')
if [ "$SLAM_KIND" = toolbox ]; then
    ROS_SUPER_CLIENT=False setsid "${SIGINT[@]}" ros2 launch turtlebot4_navigation slam.launch.py >"$DIR/slam.log" 2>&1 &
else
    # RTAB-Map: wheel odom as the guess, ICP on /scan refines it and closes loops; stock_rtab.yaml has the replay numbers.
    # imu remapped away: /imu's frame "imu" has no TF on these robots, and RTAB-Map waited 0.3 s for it on every
    # message (conversion 0.39 -> 0.07 s per frame without it, 11-24 replay). rtabmap.db stays in the run folder.
    ROS_SUPER_CLIENT=False setsid "${SIGINT[@]}" ros2 run rtabmap_slam rtabmap --ros-args --params-file "$HERE/stock_rtab.yaml" \
        -p database_path:="$DIR/rtabmap.db" -r scan:=/scan -r map:=/map -r imu:=/rtabmap_unused_imu >"$DIR/slam.log" 2>&1 &
fi
SLAM=$!
ROS_SUPER_CLIENT=True setsid "${SIGINT[@]}" ros2 bag record -o "$DIR/bag" "${TOPICS[@]}" >"$DIR/bag.log" 2>&1 &   # needs the full graph
BAG=$!
ROS_SUPER_CLIENT=False setsid "${SIGINT[@]}" python3 "$HERE/monitor.py" &
MON=$!
setsid "${SIGINT[@]}" bash "$HERE/laptop_teleop.sh" >"$DIR/teleop.log" 2>&1 &
PAD=$!

stop() {
    trap '' INT
    kill -INT -$MON 2>/dev/null; wait $MON 2>/dev/null
    kill -INT -$PAD 2>/dev/null; wait $PAD 2>/dev/null
    echo; echo "saving map..."
    ROS_SUPER_CLIENT=False timeout 30 ros2 run nav2_map_server map_saver_cli -f "$DIR/map" \
        --ros-args -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 >"$DIR/map_saver.log" 2>&1 \
        && echo "map saved" || echo "MAP SAVE FAILED (see $DIR/map_saver.log)"
    kill -INT -$BAG; wait $BAG
    kill -INT -$SLAM; wait $SLAM
    if [ "$DEPTH" = 1 ]; then
        B='^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record'
        pi "pkill -INT -f '$B'; for i in \$(seq 40); do pgrep -f '$B' >/dev/null || break; sleep 1; done"
        pi bash oakd_depth.sh off | tee "$DIR/oakd_off.log"
        pi "source /etc/turtlebot4/setup.bash; ros2 bag info ~/bags/$NAME 2>&1 | grep -E 'Duration|Bag size|stereo/image_raw '" | cut -c1-120
        # .copied marks a finished copy (rsync writes metadata.yaml before the mcap); rerun the same rsync to resume
        setsid nohup bash -c "rsync -a --partial -e 'ssh -o HostKeyAlias=tb$ROBOT' ubuntu@10.42.0.1:bags/$NAME/ '$DIR/pi_bag/' \
            && touch '$DIR/pi_bag/.copied' && echo 'copy done'" >"$DIR/copy.log" 2>&1 </dev/null &
        echo "Pi depth bag copying (~1 min per minute driven): stay on the hotspot until $DIR/copy.log says 'copy done'"
    fi
    python3 "$HERE/summary.py" "$DIR" | tee "$DIR/summary.txt"
    echo "video:  python3 ~/tb4/make_video.py $DIR"
    exit 0
}
trap stop INT
echo "Wait for GO, then drive. Press Enter back on the X to stop."
read -r
stop
