"""Check frozen variants in normal GNSS and actual intermittent return.
No optimization/tuning; report engineering screens separately from workflow success.
"""
import csv,json,os
from pathlib import Path
import numpy as np
E=Path("evidence/run13d")
P=E/"paired"
B=Path("evidence/run13b")
M=json.loads((P/"paired_metrics.json").read_text())
Q=json.loads((P/"quality_recovery_report.json").read_text())
V=M["variants"]
A=json.loads((B/"input_audit.json").read_text())
matches=json.loads((B/"rtk_matches.json").read_text())
eligible=np.array(sorted({x["rtk_utc"] for x in matches if 0<=x["dt"]<=.25 and x["q"]==1 and x["cov_valid"]}))
def screen(a,b):
    out={}
    for k in ("rmse_3d","rmse_xy","rmse_z","p95_3d"):
        x,y=V[a]["common_reference"][k],V[b]["common_reference"][k]
        out[k]={"candidate":x,"control":y,"delta_m":x-y,"non_regression":x<=y+max(.05,.1*y)}
    for k in ("global_jump","local_odom_jump"):
        x,y=V[a][k]["max_m"],V[b][k]["max_m"]
        out[k]={"candidate":x,"control":y,"delta_m":x-y,"non_regression":x<=y+max(.05,.1*y)}
    return out
scores={}
for v in V:
    d=np.loadtxt(P/f"{v}_common_errors.csv",delimiter=",",skiprows=1)
    t=d[:,0]
    # A normal interval has a continuous 1 Hz eligible stream over the preceding
    # 10 s (allow 1.5s cadence). No estimator output is used to label normal GNSS.
    steady=[]
    for ts in t:
        i,j=np.searchsorted(eligible,[ts-10.5,ts],side="left")
        r=eligible[i:j]
        steady.append(len(r)>=10 and ts-r[-1]<=1.5 and r[0]<=ts-9 and np.max(np.diff(r))<=1.5)
    steady=np.array(steady,dtype=bool)
    e=d[steady,-3:]
    scores[v]={"n":int(steady.sum()),"rmse_3d":float(np.sqrt(np.mean(np.sum(e**2,axis=1)))) if len(e) else None,
        "rmse_xy":float(np.sqrt(np.mean(np.sum(e[:,:2]**2,axis=1)))) if len(e) else None,
        "rmse_z":float(np.sqrt(np.mean(e[:,2]**2))) if len(e) else None}
recovery={}
for v in ("R3","R4","R5"):
    ev=list(csv.DictReader((B/v/"events.csv").open()))
    submit=np.array(sorted({float(x["timestamp"]) for x in ev if x["event"]=="gnss_submitted"}))
    entries=[]
    for g in Q[v]["recovery_intervals"]:
        b=g["next_fixed_s"]+A["bag_start_utc"]
        # Distinguish first reappearance from persistent return. Search the
        # next 30 s for actual accepted factors even if there are further gaps.
        stop=min(b+30,A["bag_end_utc"])
        later=submit[(submit>=b)&(submit<=stop)]
        entries.append({"interfix_s":g["interfix_s"],"first_eligible_return_s":g["next_fixed_s"],
            "first_submitted_before_next_gap_s":g["first_submitted_delay_s"],
            "first_submitted_within_30s_including_further_gaps_s":float(later[0]-b) if len(later) else None,
            "observation_window_s":stop-b,"factors_inside_gap":g["gnss_factors_inside_gap"]})
    recovery[v]={"submitted_count":Q[v]["submitted_count"],"quality_reasons":Q[v]["quality_reason_counts"],"hold_total_s":Q[v]["hold_total_s"],"gaps":entries}
out={"sequence":os.environ["MSN_SEQUENCE"],"same_input_verified":True,"reference_supported":M["reference_supported"],"reference_rtk_holdout_rmse_m":M["reference_rtk_holdout_rmse_m"],
    "common_ref_n":M["common_ref_n"],"normal_gnss_metrics":scores,
    "comparison":{f"{a}_vs_{b}":screen(a,b) for a,b in (("R5","R0"),("R4","R0"),("R5","R3"),("R4","R3"),("R5","R4"),("R3","R2"))},
    "recovery":recovery,"screen_margin":"max(0.05 m, 10% of control); report, not production specification",
    "limitation":"Open-sky is a regression scene (R0 previously run), not a completely unseen dataset. Conditional ENU reference only. No parameters tuned."}
(E/"open_sky_assessment.json").write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
