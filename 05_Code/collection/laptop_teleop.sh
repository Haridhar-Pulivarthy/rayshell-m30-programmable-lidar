#!/usr/bin/env bash
# Gamepad on the laptop -> /cmd_vel of the robot whose hotspot the laptop is on. drive.sh starts this itself; run it alone to just drive.
source ~/tb4/tb_env.sh || exit 1
export ROS_SUPER_CLIENT=False
HERE=$(dirname "$(readlink -f "$0")")
ros2 run joy joy_node --ros-args -r __node:=joy_laptop -r joy:=joy_laptop --params-file "$HERE/laptop_teleop.yaml" &
JOY=$!
trap 'kill $JOY 2>/dev/null' EXIT
# CMD_VEL=/cmd_vel_joy (auto_m30.sh): into twist_mux, which puts the gamepad over Nav2
# DS4 on a USB cable (12-02): joy sees the raw buttons, L1 = 4 and R1 = 5 instead of SDL's 9 / 10 over Bluetooth
PAD=(); lsusb | grep -qi 'Sony.*DualShock' && { PAD=(-p enable_button:=4 -p enable_turbo_button:=5); echo "DS4 on USB: L1 = button 4"; }
ros2 run teleop_twist_joy teleop_node --ros-args -r __node:=teleop_laptop -r joy:=joy_laptop -r cmd_vel:=${CMD_VEL:-/cmd_vel} \
    --params-file "$HERE/laptop_teleop.yaml" "${PAD[@]}"
