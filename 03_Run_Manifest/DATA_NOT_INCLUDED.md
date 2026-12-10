# Data not included in this package

The package holds derived results only (`02_Results_Data/`, a few MB). The raw recordings (ROS 2 bags, MCAP) total
about **390 GB** (the Drive folder measured 388 GB on 10 Dec, with the 9 Dec session) and stay on the team Google Drive. This file lists every recording that is useful but not included,
so any of it can be added later. Full per-run detail (configs, duration, path, reason): `RUN_MANIFEST.csv`.

## Where the raw data lives
| Location | What |
|---|---|
| Team Drive `My Drive/tb4-runs/<run>/` | Every run, one folder per run: `pi_bag/` (full M30 clouds, odometry, IMU, TF; the large part), `bag/` (laptop: `/m30/scan`, voxel cloud, SLAM map, TF), `configs.log`, `configs/`, `auto.log`, run notes. `d1_extras/`, `d2_extras/` hold day-level extras. `nov20_m30_mapping/` holds the 20 Nov session as zip files (two raw bags, 3D maps, 2D maps, videos). `slides_kit_1125/` holds the tables behind the 25 Nov client update. |
| Local working copy (a team laptop) `Lumotive_Data/handoff_1201`, `handoff_1203/runs` | Same runs as `tb4-runs`; used for the 6 Dec re-analysis. |

Status meanings: **USE** = cited in the report; **REFERENCE** = baseline or context, cited indirectly; **EXTRA** = valid but not
analysed; **DISCARD** = not usable (reason given). Discarded runs are kept, not deleted.

## Used in the report: 42 runs, 212.8 GB

| Run | Date | Experiment | Size GB | Pi bag | Note |
|---|---|---|---|---|---|
| `nov24-m30_mapping_long1` | 2026-11-24 | M30 default (A) long-route mapping, ~54 m (24 Nov) | 3.9 | yes | Default-config mapping reference; long2 has no pi_bag (laptop bag + rtabmap.db only). long1 bumped by a foot at ~213 s (map fine); pi_bag MCAP truncated at 3.45 GB in both local and Drive copies (unreadable end); results use the laptop bag |
| `nov24-m30_mapping_long2` | 2026-11-24 | M30 default (A) long-route mapping, ~54 m (24 Nov) | 0.46 | no | Default-config mapping reference; long2 has no pi_bag (laptop bag + rtabmap.db only). long1 bumped by a foot at ~213 s (map fine) |
| `d1_b1_health` | 2026-12-01 | Block 1 | 14.9 | yes | Long default-setting standing period also serves as frame-gap baseline |
| `d1_b2_0p5m` | 2026-12-01 | Block 2 | 10.0 | yes |  |
| `d1_b2_1m` | 2026-12-01 | Block 2 | 12.19 | yes |  |
| `d1_b2_2m` | 2026-12-01 | Block 2 | 11.19 | yes |  |
| `d1_b2_3m` | 2026-12-01 | Block 2 | 11.94 | yes |  |
| `d1_b2_5m` | 2026-12-01 | Block 2 | 9.37 | yes |  |
| `d1_b2_7m` | 2026-12-01 | Block 2 | 10.16 | yes |  |
| `d1_b3_t1m_black` | 2026-12-01 | Block 3 | 24.11 | yes | Recorder cut off; analyse pi_bag_fixed (reindexed copy). Original kept |
| `d1_b3_t1m_white` | 2026-12-01 | Block 3 | 7.44 | yes | white = single settings; white2 = combined configs (NEAR, NEAR2, mode variants) |
| `d1_b3_t1m_white2` | 2026-12-01 | Block 3 | 10.9 | yes | white = single settings; white2 = combined configs (NEAR, NEAR2, mode variants) |
| `d2_b4_r1b_A` | 2026-12-02 | Block 4 | 2.12 | yes | 3 approaches per config |
| `d2_b4_r2_NEAR` | 2026-12-02 | Block 4 | 1.39 | yes | 3 approaches per config |
| `d2_b4_r3_D` | 2026-12-02 | Block 4 | 1.46 | yes | 3 approaches per config |
| `d2_b4_r4_D` | 2026-12-02 | Block 4 | 1.78 | yes | 3 approaches per config |
| `d2_b4_r5_NEAR` | 2026-12-02 | Block 4 | 1.49 | yes | 3 approaches per config |
| `d2_b4_r6c_A` | 2026-12-02 | Block 4 | 2.15 | yes | 3 approaches per config |
| `d2_b4_r7_A` | 2026-12-02 | Block 4 | 2.8 | yes | 3 approaches per config |
| `d2_b4_r8_NEAR` | 2026-12-02 | Block 4 | 1.91 | yes | 3 approaches per config |
| `d2_b4_r9b_D` | 2026-12-02 | Block 4 | 1.42 | yes | 3 approaches per config |
| `d2_b5_r10_D2` | 2026-12-02 | Block 5 | 1.82 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r11_D2` | 2026-12-02 | Block 5 | 1.94 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r3_D` | 2026-12-02 | Block 5 | 1.7 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r4_NEAR` | 2026-12-02 | Block 5 | 1.68 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r5_A` | 2026-12-02 | Block 5 | 2.71 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r6_A` | 2026-12-02 | Block 5 | 2.55 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r7_NEAR` | 2026-12-02 | Block 5 | 1.89 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r8_D` | 2026-12-02 | Block 5 | 1.82 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_b5_r9_D` | 2026-12-02 | Block 5 | 2.12 | yes | 2 walks per recording, one config per recording, counterbalanced |
| `d2_mode_rate` | 2026-12-02 | Block M | 14.0 | yes |  |
| `d2_map_A1c` | 2026-12-02 | Mapping | 6.85 | yes | A by power-on defaults (settings files match A exactly; no configs.log) |
| `d2_map_D1b` | 2026-12-02 | Mapping | 3.8 | yes | Only D mapping run |
| `d3_dt_1p5m` | 2026-12-03 | Dark/thin targets | 2.39 | yes | One run per distance; at 4.5 m people stood near the board for part of the D_FAR window. 2.5/3.5 m and empty reference not recorded (class arrived) |
| `d3_dt_4p5m` | 2026-12-03 | Dark/thin targets | 3.26 | yes | One run per distance; at 4.5 m people stood near the board for part of the D_FAR window. 2.5/3.5 m and empty reference not recorded (class arrived) |
| `d3_lo_r1_FAR` | 2026-12-03 | Low obstacles | 3.83 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |
| `d3_lo_r2_A` | 2026-12-03 | Low obstacles | 3.37 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |
| `d3_lo_r3_LOWFINE` | 2026-12-03 | Low obstacles | 2.56 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |
| `d3_lo_r4_LOWFOCUS3` | 2026-12-03 | Low obstacles | 2.69 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |
| `d3_lo_r5_LOWFOCUS3` | 2026-12-03 | Low obstacles | 2.42 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |
| `d3_lo_r6_LOWFINE` | 2026-12-03 | Low obstacles | 2.67 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |
| `d3_lo_r7_A` | 2026-12-03 | Low obstacles | 3.61 | yes | r1_FAR path curved (before heading hold; corrected in analysis) |

## Baseline / reference: 14 runs, 27.2 GB

| Run | Date | Experiment | Size GB | Pi bag | Note |
|---|---|---|---|---|---|
| `nov13` | 2026-11-13 | Stock RPLiDAR baseline | 1.3 | no | RPLiDAR wall jitter and outer-loop map error; test_run__nov13 inside is a shake-down |
| `nov24` | 2026-11-24 | Stock RPLiDAR long-route mapping x6 (stock_long/) + one fusion run (24 Nov) | 4.16 | no | long5 = route deviation (excluded from means); fusion run out of scope (no fusion per client) |
| `nov24-m30_mapping_outer1` | 2026-11-24 | M30 default outer loop ~24 m (24 Nov) | 0.21 | no | Single run; full pi_bag in `tb4-runs/nov24-m30_mapping_outer1 (compressed)/` |
| `nov24-m30_mapping_outer1 (compressed)` | 2026-11-24 | M30 default outer loop ~24 m (24 Nov) | 4.51 | yes | Single run; full pi_bag in `tb4-runs/nov24-m30_mapping_outer1 (compressed)/` |
| `nov24_m30_wall_1m_r1` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.4 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_1m_r2` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.93 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_1m_r3` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.37 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_3m_r1` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.49 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_3m_r2` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.33 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_5m_r1` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 0.67 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_5m_r2` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.87 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `nov24_m30_wall_5m_r3` | 2026-11-24 | M30 default wall test, white plaster wall, 1/3/5 m (24 Nov) | 1.54 | yes | Default-config smear/jitter baseline (19 mm smear at 1 m) |
| `d3_lo_check` | 2026-12-03 | Low obstacles | 3.13 | yes | Config acceptance and per-band frame rate only |
| `d3_lo_check2` | 2026-12-03 | Low obstacles | 2.26 | yes | Config acceptance and per-band frame rate only |

## Valid but not analysed (candidates for future work): 16 runs, 23.2 GB

| Run | Date | Experiment | Size GB | Pi bag | Note |
|---|---|---|---|---|---|
| `run2` |  | Early stock RPLiDAR mapping run (Oct/Nov) | 0.13 | no | Pipeline shake-down |
| `nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov), folder of run1-6_nov6 | 1.1 | no | Pipeline shake-down, superseded by 13/24 Nov baseline |
| `run1_nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov) | 0.12 | no | Team-Drive copies of the runs in nov_m30_runs/nov6/; pipeline shake-down |
| `run2_nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov) | 0.18 | no | Team-Drive copies of the runs in nov_m30_runs/nov6/; pipeline shake-down |
| `run3_nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov) | 0.18 | no | Team-Drive copies of the runs in nov_m30_runs/nov6/; pipeline shake-down |
| `run4_nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov) | 0.24 | no | Team-Drive copies of the runs in nov_m30_runs/nov6/; pipeline shake-down |
| `run5_nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov) | 0.2 | no | Team-Drive copies of the runs in nov_m30_runs/nov6/; pipeline shake-down |
| `run6_nov6` | 2026-11-06 | Early stock RPLiDAR test runs (6 Nov) | 0.19 | no | Team-Drive copies of the runs in nov_m30_runs/nov6/; pipeline shake-down |
| `dry2_1123` | 2026-11-23 | First M30 drives / pipeline bring-up (23 Nov) | 0.44 | yes | Bring-up runs (outer-loop route, early driver config); not part of the comparisons |
| `dry_1123` | 2026-11-23 | First M30 drives / pipeline bring-up (23 Nov) | 0.23 | yes | Bring-up runs (outer-loop route, early driver config); not part of the comparisons |
| `mapping_run1_nov23` | 2026-11-23 | First M30 drives / pipeline bring-up (23 Nov) | 0.88 | yes | Bring-up runs (outer-loop route, early driver config); not part of the comparisons |
| `mapping_run2_nov23` | 2026-11-23 | First M30 drives / pipeline bring-up (23 Nov) | 5.48 | yes | Bring-up runs (outer-loop route, early driver config); not part of the comparisons |
| `test_nov23` | 2026-11-23 | First M30 drives / pipeline bring-up (23 Nov) | 3.74 | yes | Bring-up runs (outer-loop route, early driver config); not part of the comparisons |
| `nov24-stock-mapping1` | 2026-11-24 | Stock RPLiDAR mapping, ~45 m route (24 Nov) | 0.36 | no | Not in the 25 Nov tables (route ~45 m, not the 54 m long route); the analysed stock runs are in nov24/stock_long |
| `nov24-stock-mapping3` | 2026-11-24 | Stock RPLiDAR mapping, ~45 m route (24 Nov) | 0.26 | no | Not in the 25 Nov tables (route ~45 m, not the 54 m long route); the analysed stock runs are in nov24/stock_long |
| `d2_b5_r2` | 2026-12-02 | Block 5 mixed-config recording (A, NEAR, D) | 9.51 | yes | D sends landed 5-13 s late (slow ssh, fixed afterwards); walker very slow. Extra A/NEAR stands only |

## Discarded (kept for the record): 11 runs, 35.5 GB

| Run | Date | Experiment | Size GB | Pi bag | Note |
|---|---|---|---|---|---|
| `nov24-stock-mapping2` | 2026-11-24 | Stock RPLiDAR mapping attempt (24 Nov) | 0.03 | no | Aborted after 0.4 min / 2.7 m |
| `nov24_m30_wall_3m_r3` | 2026-11-24 | M30 default wall test 3 m, run 3 (24 Nov) | 15.82 | yes | Robot moved during the recording |
| `d2_b4_r1_A` | 2026-12-02 | Block 4 approach | 1.82 | yes | False obstacle stop ~3.4 m from the board |
| `d2_b4_r6_A` | 2026-12-02 | Block 4 approach | 2.22 | yes | Robot started crooked (worst heading offset) |
| `d2_b4_r6b_A` | 2026-12-02 | Block 4 approach | 2.29 | yes | Started from the wrong tape mark (6 m) |
| `d2_b4_r9_D` | 2026-12-02 | Block 4 approach | 2.79 | yes | Laptop Wi-Fi adapter dropped; scan/odom at 0 Hz |
| `d2_b5_r1` | 2026-12-02 | Block 5 first attempt | 2.15 | yes | Recorded on A only; config sends were not started |
| `d2_map_A1` | 2026-12-02 | Mapping attempt | 1.21 | yes | M30 dropped out seconds after scanning began (power/cable); nothing useful recorded |
| `d2_map_A1b` | 2026-12-02 | Mapping attempt | 3.24 | yes | Aborted: gamepad would not drive the robot (USB button mapping) |
| `d2_map_D1` | 2026-12-02 | Mapping attempt (D) | 2.9 | yes | Switcher stopped by mistake: ~43 s on A; only 16 m of route |
| `d3_lo_r8_FAR` | 2026-12-03 | Low obstacles drive, FAR | 1.06 | yes | Point clouds fell to 0.2 Hz ~65 s in, during the drive (suspected M30 power/link) |

## 20 Nov M30 mapping session: 5 runs, 3.5 GB (zipped)

Recorded and processed by a team member with a separate pipeline (lidar odometry, no SLAM). The sensor settings were
not logged; the clouds cover the full field at 9.2 Hz, consistent with the default configuration. Raw bags exist for
two runs; the other three have maps and videos only. All of it is in `tb4-runs/nov20_m30_mapping/`.

| Run | Status | Raw bag | Note |
|---|---|---|---|
| `m30_20261120_1456` | REFERENCE | yes | Room width −5.8 cm vs tape (technical report, Section 3) |
| `m30_20261120_1551` | REFERENCE | yes | Room width −3.1 cm |
| `m30_20261120_1601` | REFERENCE | no | Room width −1.6 cm |
| `m30_20261120_1547` | EXTRA | no | Route incomplete: the robot stopped two thirds of the way round |
| `m30_20261120_1555` | EXTRA | no | Far wall could not be fitted |

## Large media not included
| File | Size | Location |
|---|---|---|
| Side-by-side camera + point-cloud videos, Nov 13 / 24 RPLiDAR and fusion runs (`*_side_by_side.mp4`) | 30-70 MB each | `handoff_1203/runs/nov_m30_runs/...` and Drive `tb4-runs` |
| Nov 23 M30 mapping run 2 renders (`chase`, `side_by_side`, `fpv`, `timelapse`) | 3-128 MB each | `nov_m30_runs/mapping_run2_nov23/` |
| 20 Nov M30 2D/3D map exports and first-person videos (zip files) | 0.84 GB | Drive `tb4-runs/nov20_m30_mapping/` |

## Known data problems
- `nov24-m30_mapping_long1/pi_bag`: the MCAP file is truncated at 3,446,767,616 bytes in **both** the local and the Drive copy
  (no valid end record). The report's numbers for this run come from the laptop bag (`bag/`), which is intact. The
  original on the robot was likely cleared; a repair tool (e.g. `mcap recover`) may salvage the readable part.
- `d2_map_D2` (3 Dec) was interrupted and never copied off the robot.

## Session of 9 Dec: 19 runs, 86.3 GB

Local working copy: `Lumotive_Data/handoff_1209/runs`. The tables above cover the runs up to 3 Dec.

| Run | Experiment | Status | Size GB | Note |
|---|---|---|---|---|
| `d4_mapfloor_check` | Parked check of the two-band configuration (9 Dec) | REFERENCE | 1.8 | Parked check that the two-band configuration loads and both bands report |
| `d4_map_F1` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | EXTRA | 9.6 | Morning run driven by keyboard, 11 min; start and end scans do not align (ICP fit 12 %), so the return error cannot be measured |
| `d4_map_A1` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | EXTRA | 1.2 | Aborted after 1.6 m |
| `d4_map_F2` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 6.9 |  |
| `d4_map_F3a` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 7.6 | Lab crowded during the run |
| `d4_map_F3b` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 7.0 | Chairs had moved since F3a. The upload log flagged a size mismatch for this folder; both bags open and read (67,651 and 67,420 messages) |
| `d4_map_F4` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 5.4 | Lab empty |
| `d4_map_A1b` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 6.5 |  |
| `d4_map_A2b` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 5.8 |  |
| `d4_map_D1` | Whole-room mapping on TurtleBot 1 with low objects on the route (9 Dec) | USE | 2.5 |  |
| `d4_lo_r1_F` | Low obstacles: straight drive toward five floor objects with the two-band configuration (9 Dec) | USE | 4.7 |  |
| `d4_lo_r2_F` | Low obstacles: straight drive toward five floor objects with the two-band configuration (9 Dec) | USE | 4.0 |  |
| `d4_stop_A1` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | EXTRA | 3.3 | The robot never drove |
| `d4_stop_A1b` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | USE | 4.6 |  |
| `d4_stop_A2` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | USE | 5.0 |  |
| `d4_stop_A3` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | USE | 4.1 |  |
| `d4_stop_D1` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | USE | 3.2 |  |
| `d4_stop_D2` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | USE | 1.6 |  |
| `d4_stop_D3` | Stop test: robot drives at a whiteboard and stops itself when the M30 reads 0.70 m (9 Dec) | USE | 1.5 |  |
