# Programmable LiDAR on a TurtleBot 4: course repository

Team Rayshell, Northeastern University Seattle (CS 6966, Fall 2026). Industry partner: Lumotive.
Final version, 10 Dec 2026 (release `v1.0`).

**What this is.** An independent test of whether reprogramming the scan of Lumotive's M30 LiDAR helps a mobile
robot, compared with the sensor's own default settings and with the TurtleBot 4's stock 2D LiDAR. Fieldwork ran from
13 Nov to 9 Dec 2026: 107 recordings, of which 57 are used in the results.

**Start here:** `01_Report/Final_Deliverable_Report.pdf`.

## Confidentiality: what is not in this repository
The M30's configuration interface and its settings are confidential to Lumotive. This repository is the copy for
course staff, so it describes each scan configuration by its role and leaves out the sensor detail:

| Not here | Where it is |
|---|---|
| The scan configuration files | Lumotive's copy of the package |
| The script that sends configurations to the sensor | Lumotive's copy of the package |
| The technical report, the drop-off detection study and the open questions for Lumotive | Delivered to Lumotive |
| The script that starts an M30 run (it holds the sensor's network setup) | Lumotive's copy of the package |
| Result files and scripts for tests of individual sensor modes | Lumotive's copy of the package |
| Raw recordings (ROS 2 bags, about 390 GB) | Team Google Drive, shared with Lumotive |

Three things differ from Lumotive's copy as a result:
- Configurations carry role-based labels (`DEFAULT`, `FAR`, `NEAR`, ...). The list is in `04_Scan_Programs/`.
- Run names that contained a configuration code use the role-based label instead.
- The sensor's ROS topic names in the scripts are placeholders (`/m30/points_0`).

The scripts here are complete and are the ones that produced the result files, but with these labels they will not
run against the raw recordings unchanged. To re-run the analysis, use Lumotive's copy.

## Contents
| Folder | Contents |
|---|---|
| `01_Report/` | The Final Deliverable Report (docx, pdf). |
| `02_Results_Data/` | The derived numbers behind the report, one CSV per experiment, plus `REPRODUCIBILITY.md`. |
| `03_Run_Manifest/` | `RUN_MANIFEST.csv`: every recording with date, experiment, configurations, status (used, reference, extra, discarded) and reason. `DATA_NOT_INCLUDED.md`: where the raw recordings live. |
| `04_Scan_Programs/` | The role of each configuration label. No settings. |
| `05_Code/` | Analysis scripts, the robot-side scripts (adaptive rule, 2D scan, driving and recording), `SETUP.md` and `MOUNT_GUIDE.md`. |
| `06_Media/` | The one-slide summary and 15-second side-by-side video made for Lumotive's marketing team, a 3D map render (video and still), 2D maps, a dark-target scene, and a clip of live switching. |
| `docs/` | Project Plan, final presentation slides, and `AI_USE.md` (how AI tools were used). |

## Headline results
- The sensor can be reconfigured while it scans, in about 1.2 s.
- A near-range configuration measures a bright board cleanly down to 0.45 m. The default stops at about 1.0 m and
  reads the board 9-10 cm too near at 0.6-0.8 m. A walking person showed the same.
- A far-range configuration cuts range noise at 3-7 m by 35-40 %.
- Switching between those two while driving matched the better of the two at both ends of an approach. With the same
  switching rule, the one whole-room mapping run on 2 Dec came out worse. A repeat on 9 Dec did not show that.
- Told to stop 0.70 m from a whiteboard, the robot stopped at 0.79-0.81 m with the default and at 0.72-0.73 m with
  the switching rule (three runs each).
- A two-band configuration (map-and-floor) mapped the lab route in four runs with a return-to-start error of
  3.7-13.3 cm, and detected floor objects 11-35 cm tall from 8.2-9.2 m at 11.2 Hz.
- A three-band configuration focused on the strip below the horizon extends reliable detection of 10-30 cm floor
  objects from 5.8-8.2 m to 8.8-10.2 m, at 7.4 Hz instead of about 9 Hz.
- Against the stock 2D LiDAR, the default M30 returns a range on 96 % against 80 % of front beams, and its 3D map
  measures the room's width within 2-5 cm of the tape.

## Setup and usage
Python 3.10 or later, then `pip install rosbags numpy scipy matplotlib`. No ROS installation is needed.
`05_Code/README.md` lists the command for each experiment and the result file it produces. `05_Code/analysis/run_all.sh`
runs all of them; `repro_check.py` compares a re-run with an earlier output folder.
