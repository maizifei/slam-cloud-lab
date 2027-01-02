# Map-5-P/Q/R

Parent run 53160575667: all 4 jobs success. MAG4D exact sensor delivery, native pose counts Campus 12032 / Circle 7623, full native archived. Previous match only 35/241 and 33/153 because scan-end gate rejected LIO state before last raw point; indexed complete tails and fully bracketed compensation cover 240/241 and 152/153 locally. P uses exact native per-point clocks, recorded latest callback receipt proxy, zero extrapolation. Reference only used for initial bounded anchor and diagnostic score; no independent truth/factor admission.

FPV2 N preserved 99/99 original scans with 99.64..100.12 ms point-time spans. O reverified C1 max_end historical pose and CDR frame lio_world->imu, not a proof of physical Ouster header origin. Q tests both max_end and max_start using the actual respective historical LIO trajectories and historic candidate extrinsic, same first frozen binding and previously unused 71-scan cohort. Uses full point brackets, no extrapolation, last dependent state timestamp recorded. No GNSS or reference in matching, no formal clock certification.

R runs frozen current candidate H and G-native controls independently of P/Q: original C1 CDR contents and record epochs preserved, IMU topic alias only, common terminal LIO omitted only if less than 80ms real IMU support. Historical core, source rates, explicit recorded_2hz GNSS gate and baseline causal covariance policy. No map factors, truth or synthetic tail; actual graph factors and callback receipts required. Historical GNSS zero lever arm remains unqualified; no formal accuracy.

After P/Q/R, qualify map observations and frame initialization before actual map-only HF and joint GNSS/map diagnostics. Never claim improved absolute accuracy from map self-consistency or shared GNSS alone.
