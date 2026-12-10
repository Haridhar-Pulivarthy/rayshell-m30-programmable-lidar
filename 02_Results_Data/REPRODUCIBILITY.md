# Reproducibility check (6 Dec 2026)

During the field days, the analyses were run while recordings were still being copied off the robot. On 6 Dec every
analysis was re-run from scratch on the complete recordings (`05_Code/analysis/run_all.sh`) and compared with the
session-time outputs (`05_Code/analysis/repro_check.py` and direct comparison of the JSON outputs).

| Analysis | Runs | Comparison | Result |
|---|---|---|---|
| Block 1-2 wall sweep (`m30_sweep.py`) | `d1_b2_*` (6) | 717 numbers | identical (max relative difference 1e-5) |
| Block 3 scene (`m30_scene.py`) | `d1_b3_t1m_white` | 340 numbers | identical (max 5e-8) |
| | `d1_b3_t1m_white2`, `_black` | 88 + 99 numbers | identical (max 4e-8); `_black` read from the Day 1 repaired copy `pi_bag_fixed` (the original `pi_bag` is unreadable) |
| Block 4 approach (`m30_board.py`) | 9 runs | 8,237 frames | identical (max 9e-5) |
| Block 5 person (`m30_person.py`) | 9 runs | 62 stands | identical (max 4e-4) |
| Mapping (`m30_mapdrift.py`, `m30_xreturn.py`, `m30_room3d_fit.py`) | 4 runs | all summary values | identical |
| Dark targets (`m30_dark.py`) | 2 runs | 6 rows | identical |
| Low obstacles (`m30_lowobj.py`) | 8 runs | 42,882 frame-object rows | identical point counts; range values within 1 µm |

**Summary numbers that changed in the report** (the data did not change; how it was summarised did):

| Item | Session-time figure | Report figure | Why |
|---|---|---|---|
| D mapping run, time on the near setting | 81 % (live switcher log) / 70 % (analysis) | 70-81 % | Different denominators (decisions while driving vs all recorded frames). Both reported. |
| D mapping run, configuration switches | 13 | 11 | 13 configuration sends = initial far setting + 11 switches + final reset to default. |
| D mapping run, long-range returns | "beyond 6 m: 6.1 % → 1.7 % of points" | ~3,100 → ~570 points per frame beyond 6 m (share 6.5 % → 4.7 %) | Re-measured on the full clouds with `m30_maprange.py`; the session figure's source could not be traced. |
| Low obstacles, FAR detection rates | e.g. 54 / 84 / 69 % | 55 / 86 / 70 % | Rounding in the session table; per-frame data identical. |
| Power bank detection range | ~2 m | ~1 m (≥ 80 % rule) | The ≥ 80 % rule applied consistently. |
| Block 3 table | values from both whiteboard runs mixed | one table per run | The robot was re-placed between runs; mixing them was not like-for-like. |

**Data problem found:** `nov24-m30_mapping_long1/pi_bag` is truncated (both copies). Its mapping numbers come from
the laptop bag and are unaffected; it is excluded from `mapping_range.csv`.
