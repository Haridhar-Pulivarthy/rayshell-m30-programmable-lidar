# Setup: lab laptop, robot and M30

This file covers what is needed to collect new data the way we did. Reproducing our results from the recordings
needs none of it (see `README.md`). The steps describe our lab setup: TurtleBot 4 robots on a shared base, driven
from an Ubuntu laptop over each robot's own Wi-Fi hotspot. Each step says what to do and why we set it up that way.

No password is written in this file or in the scripts. The robots use the stock TurtleBot 4 defaults, which are in
the TurtleBot 4 user manual. The drive scripts read the robot's password from the environment variable `PI_PASS`.

## 1. Lab laptop (once, about 30 minutes)

1. Install Ubuntu 24.04, then ROS 2 Jazzy desktop.
2. Install the ROS packages we used:
   ```
   sudo apt install ros-jazzy-turtlebot4-desktop ros-jazzy-turtlebot4-navigation \
     ros-jazzy-slam-toolbox ros-jazzy-rtabmap-ros ros-jazzy-nav2-map-server ros-jazzy-joy \
     ros-jazzy-teleop-twist-joy ros-jazzy-twist-mux ros-jazzy-rosbag2-storage-mcap python3-opencv ffmpeg
   ```
3. Put the collection scripts in `~/tb4`. The scripts look for their helpers there.
4. Join the robot's hotspot (Section 3), then install your SSH key on each robot with `ssh-copy-id`. After this,
   `ssh -o HostKeyAlias=tb<N> ubuntu@10.42.0.1 true` must work without asking for a password. The drive scripts
   depend on it.
5. Optional, only for the 3D videos and the wall analysis: a separate Python environment with
   `kiss-icp rosbags numpy matplotlib`. It is separate so that pip packages do not clash with the Python that ROS
   uses.

There is no setup script for the laptop. The list above is complete.

## 2. Robot SD card

A replacement card takes these steps, in this order.

1. Flash Clearpath's `turtlebot4_jazzy_standard_2.0.2.img` with nothing on the card mounted, then verify the write.
   A mounted old filesystem corrupted one of our flashes.
2. With the card in the laptop's SD slot, run `sudo bash ~/tb4/patch_card.sh <N>`, where N is the robot's number.
   It changes only the card:
   - it turns off automatic updates, so the kernel and packages stay as tested for the whole study;
   - it sets `ClassicBondedOnly=false`, without which the gamepad shows as connected but never appears as a joystick;
   - it installs your SSH key (an optional second argument gives the key path);
   - it sets the discovery server ID to N, because the lab numbers each base's server by robot;
   - it sets the hotspot name to `Turtlebot4-<N>`, so the laptop cannot join the wrong robot.
3. Put the card straight into the Pi's slot. The robot does not boot through the SD extension ribbon.
4. On the Pi, run `curl http://192.168.186.2/ros-config`. The number of `;` characters before the address is the ID
   the base expects. If it differs from N, run `set_disc_id.sh <ID> <Pi wlan0 MAC>` on the Pi. The script refuses to
   run unless the MAC address and the base's ID both match, so it cannot change the wrong robot.
5. The first run of a drive script sets the clock (Section 4). Pair the gamepad once (Section 5).

`patch_card.sh` has two values that depend on the laptop and the image. The card device is `/dev/mmcblk0`, a
built-in SD slot; a USB card reader shows up as `/dev/sdX` instead, and the script notes where to change it. The
file owner `1000:1003` is the `ubuntu` user on the stock image, and it stays correct as long as the image is the same.

**Which card is in which robot does not matter.** Our cards moved between robots as they were free. The rule is
that the card's discovery ID must match what its base expects (step 4), and `set_disc_id.sh` fixes a mismatch after
a swap. One of our bases expects ID 0, and `tb_env.sh` handles that case.

**On a shared base, never press Apply in `turtlebot4-setup`.** It sends the ROS configuration and the time settings
to the base and reboots it. Our bases were shared with another class, so everything we changed lives on the SD card
only. We lost one card's hotspot when someone ran `turtlebot4-setup` on it. Someone with their own base can use Apply
freely and pick any ID, as long as the card and the base agree.

## 3. Wi-Fi

Each robot runs its own hotspot, named `Turtlebot4-<N>` by `patch_card.sh`. The laptop joins it and reaches the
robot at `10.42.0.1`. The laptop has no internet while it is connected.

The hotspot password and the robot's SSH password are two different stock defaults. `patch_card.sh` changes only the
hotspot name, never a password. To set your own hotspot password, change the `password:` line in
`/etc/netplan/50-wifis.yaml` on the card before the first boot. Using the SSH password for the hotspot makes the
connection spin forever with `4WAY_HANDSHAKE_TIMEOUT`.

A second Wi-Fi adapter is optional. We used a TP-Link Archer T3U (5 GHz, USB) so that the robot hotspots go on the
adapter and the laptop's internal card keeps the internet. `robot_wifi.sh` is all it needs. Run it in a terminal on
the laptop itself, because NetworkManager refuses these changes over SSH. The adapter dropped a few times in one
day. Without one, join the hotspot from the Wi-Fi menu.

## 4. Robot clock

After every boot the Pi's clock reads July 2025. The Pi has no real-time clock, and in hotspot mode it has no
internet, so it never synchronises. The base takes its time from the Pi, so both are wrong. This matters because
the mapping software drops scans with bad timestamps, and navigation stops once the laptop and the Pi differ by
about 2 seconds.

`drive.sh` and `drive_m30.sh` fix this at the start of every run. They set the Pi's clock from the laptop over an
SSH connection that is already open, so the connection set-up does not add 1 to 2 seconds of error. Then they
restart the base's time service so it follows the Pi, and they require the two clocks to agree within 0.5 seconds.

If the script reports that the clock is still off, run it once more. It has never failed twice for us. If it does,
the usual cause is that key-based SSH is not set up (Section 1, step 4).

We did not try the cleaner fix, which is to have the laptop serve time to the Pi.

## 5. Gamepad

Each robot's gamepad is paired with the robot, not the laptop, so that driving keeps working if the Wi-Fi link to
the laptop drops. Run `pair_ds4.sh` once per card and hold Share and PS until the light double-flashes. After that,
one press of PS reconnects it, also after a reboot. The card setup in Section 2 already applies the Bluetooth fix.

As a fallback, `laptop_teleop.sh` drives from a gamepad paired to the laptop. The number of its L1 button differs
between machines: check the `/joy_laptop` topic and set `enable_button` in `laptop_teleop.yaml`.

## 6. M30 mount

The M30 sits on our 3D-printed mount on the robot's top plate, above the stock 2D LiDAR. The assembly steps are in
`MOUNT_GUIDE.md`, with a photo of each step.

## 7. M30 power, network and driver

The power supply, network addresses and driver for the M30 are described in the Lumotive copy of this
package. They are left out here because they include details of the sensor that belong to Lumotive.

## 8. Lab-specific values in one place

| Value | Where it is used |
|---|---|
| `~/tb4` | folder the collection scripts expect on the laptop |
| `Turtlebot4-<N>` | hotspot name of robot N |
| `10.42.0.1` | the robot's address on its own hotspot |
| `192.168.186.2` | the base, as seen from the Pi |
| `PI_PASS` | environment variable holding the robot's password, read by the drive scripts |
| M30 and Pi sensor-subnet addresses | Lumotive copy only |
