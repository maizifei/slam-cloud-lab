# Map-5-V-R1 / X / U-R1 / Y

2027-01-02. Parent 53228504707: S-R1/U/W passed diagnostic evidence; V failed before replay because recorded_2hz and 1 Hz are unsupported together. No core/frontend/candidate runtime change.
- V-R1: exact failed V CDR plus verified S-H baseline, native standalone_1hz, covariance-weighted heading, existing 10 m sigma cap. Preserve all source fix statuses, never manufacture RTK evidence. Zero factors or no heading lock are informative; actual association accounting is mandatory.
- X: same G-native CDR as R, fixed 20 and 40 m heading spans, 20 m + recovery. Same W common reference transform and epochs; no per-arm alignment. Diagnostic reference only.
- U-R1: fixed +/-0.2 s time hypotheses and bounded 0.5 m lever sensitivity on unchanged U disjoint splits. Choose by train objective only, do not certify or promote.
- Y: MAG4D source-native coordinate hypothesis EPSG:32652 vs adjacent zones, no translation fit; no claim of published CRS, vertical datum, independence or lever-arm calibration.
- No algorithm or formal admission, no joining GNSS and map without certified map-to-ENU and evidence. Preserve all logs and failures for the next iteration.
