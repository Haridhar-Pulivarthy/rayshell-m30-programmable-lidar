# Code

Configuration labels, run names and sensor topic names in this copy are role-based or placeholders (see the top-level
README). The scripts are otherwise the ones that produced `02_Results_Data/`.

## analysis/: one script per experiment
Python 3.10+ with `pip install rosbags numpy scipy matplotlib`. No ROS installation is needed: `bagread.py` reads the
ROS 2 bags (MCAP) with `rosbags`, and uses `rosbag2_py` if ROS 2 Jazzy is present.

Each script expects the run folders in a folder named `runs/` next to the scripts. A run folder holds `pi_bag/` (the
sensor's point clouds and the robot's odometry) and/or `bag/` (laptop: SLAM, scan), plus `configs.log`, which records
when each configuration was sent.

| Experiment | Script | Output |
|---|---|---|
| Wall at 0.5 to 7 m, robot parked | `m30_sweep.py` | jitter, smear, range error and frame rate per configuration (`block2_wall_sweep.csv`) |
| Board at 1 m with a wall behind it | `m30_scene.py` | board smear and wall jitter per configuration (`block3_scene.csv`) |
| Driving toward a whiteboard | `m30_board.py` | per-frame board range and smear against odometry distance (`block4_*.csv`) |
| Person walking in and out | `m30_person.py` | per-stand range, jitter and stray points (`block5_person_stands.csv`) |
| Frame rate | `m30_rate.py` | frame times from the sensor's timestamps (`frame_rates.csv`) |
| Whole-room mapping | `m30_mapdrift.py`, `m30_xreturn.py`, `m30_room3d.py`, `m30_room3d_fit.py`, `m30_maprange.py` | return-to-start error, end-pose check, 3D room size, long-range share (`mapping_*.csv`) |
| Dark and thin targets | `m30_dark.py` | `dark_targets.csv` |
| Low objects on the floor | `m30_lowobj.py` | per-frame points on each object (`lowobj_*.csv`) |
| November baseline against the stock LiDAR | `metrics.py`, `summary.py`, `m30_wall.py` | `baseline_nov_*.csv` |
| Session of 9 Dec: stop test, two-band mapping, low objects | `m30_safestop.py`, `m30_xreturn_1209.py`, `m30_room3d_fit.py`, `m30_lowobj_1209.py` | stop position and reading error (`safety_stop.csv`); return-to-start error with the real end position and room size (`mapping_summary.csv`); detection by distance (`lowobj_detection.csv`) |
| All of the above except the 9 Dec session | `run_all.sh` | four parallel groups |
| Figures | `figs/fig_b4.py`, `figs/fig_person.py`, `figs/fig_lowobj.py`, `figs/render3d.py` | report figures and the 3D map video; palette in `figs/style.py` |
| Check | `repro_check.py` | compares a re-run with an earlier output folder |

Exact argument lists are in `run_all.sh`. Shared helpers: `m30_compare.py` (cloud decoding, configuration windows,
renders), `bagread.py`, `m30_drift.py` (floor fits).

## collection/: what ran on the robot
| File | Role |
|---|---|
| `m30_auto.py` | Adaptive rule D. It reads the 2D scan and takes the 5th-nearest return in a 0.8 m lane ahead. Below `--near` m for 3 scans in a row it asks for the near configuration; above `--far` m for about 1 s it asks for the far one. The December runs used `--near 2.6 --far 3.2`. |
| `m30_scan.py` | Turns the sensor's cloud into a 2D scan (0.2-0.7 m above the floor) and a 10 cm voxel cloud for SLAM. |

| `drive.sh`, `monitor.py`, `summary.py` | Start one run with the stock 2D LiDAR from the laptop (November baseline): set the robot's clock, record, map, and write the run summary. `stock_rtab.yaml`, `m30_rtab.yaml` and `m30_slam.yaml` hold the mapping parameters. |
| `m30_approach.py` | Drives the robot straight for a set distance, or until the sensor reads a set distance ahead. Used for the approach test, the low-object drives and the stop test. |
| `tb_env.sh` | ROS 2 network settings for the robot whose hotspot the laptop is on, and the helper for ssh to the robot. |
| `laptop_teleop.sh`, `laptop_teleop.yaml`, `kbd_teleop.py`, `pair_ds4.sh`, `ds4_bond.sh` | Driving by gamepad or keyboard, and pairing the gamepad. |
| `copy_pending.sh` | Copies recordings off the robot after a session. |
| `patch_card.sh`, `set_disc_id.sh`, `robot_wifi.sh` | One-time setup of a robot's SD card and of the laptop's Wi-Fi profiles. |

Two scripts are in Lumotive's copy only, because they use Lumotive's interface or the sensor's network setup:
`m30_cfg.sh`, which sends a configuration to the sensor (`m30_auto.py` calls it), and the script that starts an M30
run. The scripts assume our lab's TurtleBot 4 setup. `SETUP.md` explains that setup, and `MOUNT_GUIDE.md` shows how
the mount is assembled, with photos.

The scripts contain no password. `drive.sh` reads the robot's password from the environment variable `PI_PASS`, and
`patch_card.sh` takes the path of your SSH key as its second argument. We made these edits after the last lab
session, so they have not been run on the robot.
