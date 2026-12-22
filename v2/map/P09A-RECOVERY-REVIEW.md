# V2-P1-09-A native recovery review

Completed run [51040595516](https://github.com/maizifei/slam-cloud-lab/actions/runs/51040595516), commit c4c1869c4784735bcc4105c914ee853bd7df361e; all five jobs succeeded. Native graph profile receipts and paired result archived beside this review. All six original artifacts downloaded and SHA-256 verified before review; original result artifact 17540646708, nominal 17539363497, ramp3 17541170435, ramp8 17539734617, base 17539846520, policy audit 17538672452. Artifact digests pinned in subsequent request for reused inputs. Native adjacent output step at the reported peak independently recomputed directly from raw enu_world.csv.

| Profile | 15s raw peak step (m) | max motion-proxy residual (m) | antenna innovation settle (s) | terminal innovation RMSE (m) | strict screens |
|---|---:|---:|---:|---:|---|
| nominal | .440870 | .429544 | .5 | .010666 | fail |
| ramp3 | .088642 | .092140 | 3.2 | .010371 | pass |
| ramp8 | .029119 | .064833 | 6.6 | .008607 | pass |

Ramp3: rapid convergence baseline; ramp8: conservative continuity baseline. No production promotion. 16 control-point horizontal RMSE ~.149m across profiles; retain both physical height datum conventions and no query-fit results. GNSS antenna innovation is not absolute reference truth. Motion proxy is causal constant-velocity LIO extrapolation, not exact HF correction. All profiles native replay with 5826 LIO, no map factors, original graph/measurement model, GNSS association max ~10.05ms. Nominal 1159 factors, ramp profiles 1157 (two during confirmation).

Evaluator-only shadow peak step ~.06746m, maximum proxy residual .002405m, settling 5.8/6.0/7.0s. Transient max raw-vs-shadow deviations ~.721/.538/.131m. Not native ROS output or tested in live closed loop. Since ramp8 native peak is already 2.91cm, do not add a continuous-output implementation yet. Revisit only if actual map/GNSS source transitions require a separate control output. Ramp3 frozen seed for spatial P09-B1; selection is an engineering decision, not generalized across datasets.
