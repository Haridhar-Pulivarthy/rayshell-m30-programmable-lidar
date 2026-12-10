#!/bin/bash
# Re-run every analysis on the complete local bags (6 Dec 2026). Outputs -> out/ and runs/viz_1202/ (workspace copy).
export PYTHONIOENCODING=utf-8 MPLBACKEND=Agg
cd "$(dirname "$0")"
g1() {
python m30_sweep.py runs/d1_b2_0p5m:50 runs/d1_b2_1m:100 runs/d1_b2_2m:200 runs/d1_b2_3m:300 runs/d1_b2_5m:500 runs/d1_b2_7m:700 --out out/d1_b2_sweep_all.json > out/d1_b2_sweep_all.log 2>&1
python m30_sweep.py runs/d1_b1_health --out out/d1_b1_health_sweep.json > out/d1_b1_health_sweep.log 2>&1
for r in white white2 black; do python m30_scene.py runs/d1_b3_t1m_$r --target-cm 100 --wall-cm 500 --out out/d1_b3_t1m_${r}_scene.json > out/d1_b3_t1m_${r}_scene.log 2>&1; done
python m30_rate.py d1_b3_t1m_white > out/rate_d1_b3_t1m_white.log 2>&1
}
g2() {
python m30_person.py d2_b5_r3_D d2_b5_r4_NEAR d2_b5_r5_A d2_b5_r6_A d2_b5_r7_NEAR d2_b5_r8_D d2_b5_r9_D d2_b5_r10_D2 d2_b5_r11_D2 d2_b5_r2 --csv out/b5_person.csv > out/b5_person.log 2>&1
python m30_rate.py d2_mode_rate > out/rate_d2_mode_rate.log 2>&1
}
g3() {
python m30_board.py d2_b4_r1b_A d2_b4_r2_NEAR d2_b4_r3_D d2_b4_r4_D d2_b4_r5_NEAR d2_b4_r6c_A d2_b4_r7_A d2_b4_r8_NEAR d2_b4_r9b_D --csv out/b4_board.csv --plot out/b4_board.png > out/b4_board.log 2>&1
python m30_dark.py > out/dark.log 2>&1
}
g4() {
M="d2_map_A1c d2_map_D1b nov24-m30_mapping_long1 nov24-m30_mapping_long2"
python m30_mapdrift.py $M --plot out/map_drift.png > out/mapdrift.log 2>&1
python m30_xreturn.py $M > out/xreturn.log 2>&1
python m30_roomsize.py $M --plot out/room_size.png > out/roomsize.log 2>&1
python m30_room3d.py $M --save --plot out/walls3d.png > out/room3d.log 2>&1
python m30_room3d_fit.py $M > out/room3d_fit.log 2>&1
python m30_lowobj.py d3_lo_r1_FAR:0.330 d3_lo_r2_A:0.305 d3_lo_r3_LOWFINE:0.315 d3_lo_r4_LOWFOCUS3:0.330 d3_lo_r5_LOWFOCUS3:0.287 d3_lo_r6_LOWFINE:0.305 d3_lo_r7_A:0.262 d3_lo_r8_FAR:0.279 --csv out/lowobj.csv --plot out/lowobj.png > out/lowobj.log 2>&1
}
g1 & g2 & g3 & g4 & wait
echo ALL DONE
