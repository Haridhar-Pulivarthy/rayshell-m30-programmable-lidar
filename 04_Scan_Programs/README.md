# Scan configurations: labels and roles

We tested 28 configurations of the M30. Their settings are confidential to Lumotive, so this file gives only the
label used in this repository and what each configuration is for. The configuration files are in Lumotive's copy of
the package.

| Label | Role | Used in |
|---|---|---|
| `DEFAULT` (also `A`) | The settings the sensor ships with. The reference for every comparison. | All experiments |
| `FAR` | Far-range configuration: lower noise at a distance, coarser image. | Wall, scene, low-object tests; far setting of rule D |
| `NEAR` | Near-range configuration: a bright object close to the sensor no longer saturates it. | Scene, approach, person tests; near setting of rule D |
| `NEAR2` | A second near-range configuration that reaches the same goal with a different setting. | Scene and person tests |
| `D` | Adaptive rule (our code, `05_Code/collection/m30_auto.py`): switches between `FAR` and `NEAR` when the nearest object ahead crosses 2.6 m, and back above 3.2 m. Its two settings are logged as `D_FAR` and `D_NEAR`. | Approach, person, mapping tests |
| `D2` | The same rule with `NEAR2` as its near setting (`D_NEAR2`). | Person test |
| `LOWFOCUS3` | Three bands, with the most detail on the strip just below the horizon. | Low-object test |
| `LOWFINE` | Two bands, with the most detail on the whole lower part of the view. Slower. | Low-object test |
| `LOWFOCUS2`, `LOWSTEP` | Earlier two-band trials of the low-band idea. | Acceptance checks only |
| `UPPER`, `FLOORBAND`, `OVERLAP` | Band-layout trials. | Day 1 checks only |
| `S01` to `S13` | Day 1 sweep: one setting changed at a time from the default. | Wall and scene tests |
| `MAP_AND_FLOOR` | Two bands for mapping and floor sensing: default settings on the upper band, near-range settings on a floor band. | Mapping, low-object and stop-test session of 9 Dec |
