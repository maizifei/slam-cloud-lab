import json,sys,pathlib,yaml,numpy as np
from factorial import IDS,verify_parameters,effects,factor_counts
B=pathlib.Path(sys.argv[1]);seq=sys.argv[2]
h=json.loads(pathlib.Path("experiments/run13e1/history.json").read_text())[seq]
M={};P={};L={};origins={};checks={}
for v in IDS:
 d=B/v;m=json.loads((d/"run10_metrics.json").read_text());M[v]=m
 P[v]=yaml.safe_load((d/"adapter_params.yaml").read_text())["/rtk_hf_estimator"]["ros__parameters"]
 L[v]=np.loadtxt(d/"lio_local.tum",ndmin=2);origins[v]=json.loads((d/"enu_origin.json").read_text())
 checks[v]={"replay":(d/"status.txt").read_text().strip()=="pass","same_control_ids":set(m["all"]["ids"])==set(h["R0"]["all"]["ids"]),"complete_historical_control_set":m["all"]["n"]==len(h["R0"]["all"]["ids"]),"lio_coverage":m["lio_samples"]>=.98*m["expected_lio_scans"],"heading_locked":bool(m["adapter"]["heading_locked"]),"no_association_rejects":all(x["association_rejected"]==0 and x["buffer_rejected"]==0 and x["buffered_over_25ms"]==0 for x in m["factors"].values()),"quality_logged":m["quality"]["rows"]>0,"native_rate":P[v]["adapter"].get("gnss_rate_hz",10)==10}
verify_parameters(P)
a=L["C00"]
for v,b in L.items():
 t=a[(a[:,0]>=b[0,0])&(a[:,0]<=b[-1,0]),0]
 e=np.column_stack([np.interp(t,b[:,0],b[:,i])-np.interp(t,a[:,0],a[:,i]) for i in (1,2,3)])
 checks[v]["paired_lio"]=len(t)>=.98*len(a) and float(np.sqrt(np.mean(np.sum(e*e,axis=1))))<=.02
 checks[v]["same_origin"]=bool(np.allclose(origins[v],origins["C00"],rtol=0,atol=1e-8))
out={"sequence":seq,"variants":M,"checks":checks,"factorial":{k:effects({v:M[v]["all"][k] for v in IDS}) for k in ("rmse_3d","rmse_xy","rmse_z")},"correction_factorial":effects({v:M[v]["correction"]["position_m"]["max"] for v in IDS}),"all_integrity_pass":all(all(c.values()) for c in checks.values())}
(B/"factorial_metrics.json").write_text(json.dumps(out,indent=2));print(json.dumps({k:out[k] for k in ("sequence","checks","factorial","correction_factorial","all_integrity_pass")},indent=2))
assert out["all_integrity_pass"]
