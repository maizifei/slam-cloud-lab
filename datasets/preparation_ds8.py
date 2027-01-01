"""Verify DS8 request-selected execution and distinct i2Nav compatibility evidence."""
import argparse, hashlib, json, math, re
from datasets.cli import ROOT, CATALOG, LEGACY, read, require
from datasets.preparation_ds7 import verify as previous_verify
from datasets.preparation_ds6 import EVIDENCE as DS6
from datasets.preparation import EVIDENCE as DS4
from datasets.dispatch import make_plan, REQUEST

EVIDENCE=ROOT/"datasets/preparation/DS8"
HEAD="50417b7095b86050925d4a81353f3f2d3efbb453"
I2=18307700659
NATIVE=18305371833
GEO={"d07":18304200688,"koide-indoor":18304241504}
RUNS={"native":52901990631,"closeout":52901990665,"geometry":52901990661,"i2nav":52901990798}
IDS={NATIVE:RUNS["native"],18304087114:RUNS["native"],18304170675:RUNS["closeout"],
     18303569857:RUNS["geometry"],**{v:RUNS["geometry"] for v in GEO.values()},I2:RUNS["i2nav"],18303288177:RUNS["i2nav"]}
PROFILE="lio-gnss-hf-i2nav-ds4-cold-compat"
FROZEN="b2e3378c238f8ba184e7be587a6ad7fe7a1e216f"
GATES={"runtime_ok","lio_count","lio_span","lio_submitted","hf_local_span","sensor_monitor_imu","sensor_monitor_gnss",
       "primary_received","motion_heading_lock","gnss_submissions","global_span","common_truth_overlap",
       "heading_lock_within_120s","lio_max_gap_under_1s","hf_global_max_gap_under_1s"}

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()

def verify(root=EVIDENCE):
    lock=read(root/"lock.json")
    require(lock["schema_version"]==1 and lock["head"]==HEAD and lock["promotion"] is False,"DS8 archive lock")
    require(set(lock["artifacts"])=={str(x) for x in IDS},"DS8 artifact set")
    files=set()
    for a,meta in lock["artifacts"].items():
        require(meta["run"]==IDS[int(a)] and re.fullmatch("[0-9a-f]{64}",meta["zip_sha256"]),"DS8 artifact identity")
        for name,h in meta["members"].items():
            p=root/a/name
            require(p.resolve().is_relative_to(root.resolve()) and p.is_file() and not p.is_symlink() and sha(p)==h,"DS8 member hash mismatch: "+name)
            files.add(p)
    require(files=={p for p in root.rglob("*") if p.is_file()}-{root/"lock.json"},"unexpected DS8 member")
    def get(a,name):return read(root/str(a)/name)
    def n(name):return get(NATIVE,"evidence/native/"+name+".json")
    def i(name):return get(I2,"evidence/i2nav-ds8/"+name+".json")
    prior=previous_verify()
    require(get(18304170675,"ds7-outcomes.json")==prior,"DS8 closeout mismatch")
    plan=make_plan(read(REQUEST),read(CATALOG),read(LEGACY),prior,sha(REQUEST))
    require(plan["native_count"]==1 and plan["geometry_count"]==2,"DS8 request scope")
    for a in (18304087114,18304170675,18303569857,*GEO.values()):
        require(get(a,"dispatch-plan.json")==plan,"DS8 request plan mismatch")
    require(n("dispatch-plan")==plan,"DS8 runtime dispatch plan mismatch")
    r=n("ds8-native-dispatch-receipt"); require(r["underlying_runtime_receipt"]=="ds7-runtime-receipt.json","unexpected underlying runtime receipt"); underlying=n("ds7-runtime-receipt"); sel=n("ds8-native-selected")
    require(r["case"]==sel["case"]==plan["native_matrix"]["include"][0] and r["request_sha256"]==sel["request_sha256"]==plan["request_sha256"]
            and r["dispatch_plan_sha256"]==sel["dispatch_plan_sha256"]==sha(root/str(NATIVE)/"evidence/native/dispatch-plan.json")
            and r["underlying_runtime_receipt"]=="ds7-runtime-receipt.json"
            and r["underlying_runtime_receipt_sha256"]==sha(root/str(NATIVE)/"evidence/native/ds7-runtime-receipt.json"),"DS8 native dispatch identity")
    require(all(r[k] is True for k in ("request_selected","explicit_reviewed_replay","replay_pass","evaluation_pass","association_pass","reference_excluded_during_replay"))
            and all(r[k] is False for k in ("generic_execution","promotion","historical_stamp_parity_claimed")),"DS8 native gate")
    require((underlying["dataset"],underlying["sequence"],underlying["contract_key"])==(r["dataset"],r["sequence"],r["contract_key"])
            and all(underlying[k] is True for k in ("exact_callbacks","replay_pass","association_pass","evaluation_pass","prepared_semantic_parity"))
            and underlying["promotion"] is False and n("sensor_delivery_audit")["all_pass"] is True,"DS8 underlying native gate")
    assoc=n("association_audit")
    require(not assoc["rejected"] and not assoc["buffered_outside_25ms"] and all(v["association_rejected"]==v["buffer_rejected"]==0 for v in assoc["counts"].values()),"DS8 native association")
    ev=n("evaluation");require(ev["reference"]["n"]==582 and ev["fixed_reference"]["n"]==326 and ev["scope"]==r["evaluation_scope"],"DS8 native evaluator scope")
    require((root/str(NATIVE)/"evidence/native/isolation.txt").read_text().startswith("PASS:"),"DS8 native isolation")
    for mode,aid in GEO.items():
        g=get(aid,"geometry-dispatch-receipt.json"); case=get(aid,"case-check.json")
        row=next(x for x in prior["geometry"] if x["mode"]==mode)
        selected={k:g[k] for k in ("dataset","sequence","mode","map_session")}
        require(selected in plan["geometry_matrix"]["include"] and all(g[k]==case[k] for k in selected)
                and g["request_sha256"]==plan["request_sha256"] and g["prior_receipt_artifact"]==row["receipt_artifact"],"DS8 geometry selection")
        archived=DS6/str(row["receipt_artifact"])/"geometry-consumer.json"
        actual=root/str(aid)/"geometry-consumer.json"
        require(read(actual)==read(archived) and g["actual_receipt_sha256"]==sha(actual) and g["archive_receipt_sha256"]==sha(archived),"DS8 geometry parity")
        require(all(g[k] is True for k in ("reviewed_matrix_match","compact_receipt_exact_match","geometry_decode_pass","reference_excluded"))
                and all(g[k] is False for k in ("registration_ready","algorithm_execution","formal_accuracy","promotion","runtime_admission")),"DS8 geometry policy")
    p=i("resolved-plan")
    require(p==get(18303288177,"resolved-plan.json") and (p["dataset"],p["sequence"],p["fusion_profile"],p["algorithm_revision"])==("i2nav-robot","building00",PROFILE,FROZEN)
            and p["b2_historical_recovery"] is False and p["historical_b2_conversion_equal"] is False and p["promotion"] is False,"DS8 i2nav profile")
    old=read(DS4/"18248050830/legacy/data-evidence/bundle-manifest.json")
    cur=i("data-evidence/bundle-manifest"); inp=i("input-manifest"); compat=i("compatibility-receipt")
    require({k:v for k,v in old.items() if k!="files"}=={k:v for k,v in cur.items() if k!="files"}
            and old["files"].keys()==cur["files"].keys() and {k for k in old["files"] if old["files"][k]!=cur["files"][k]}=={"conversion.json"},"DS8 i2nav core payload drift")
    frozen_conv=ROOT/"datasets/i2nav-compatibility/ds4-conversion.json"
    new_conv=root/str(I2)/"evidence/i2nav-ds8/data-evidence/conversion.json"
    require(sha(frozen_conv)==old["files"]["conversion.json"] and sha(new_conv)==cur["files"]["conversion.json"]==compat["fresh_conversion_sha256"],"DS8 conversion digest")
    require({k:v for k,v in read(frozen_conv).items() if k!="elapsed_s"}=={k:v for k,v in read(new_conv).items() if k!="elapsed_s"}
            and compat["ignored_nonsemantic_fields"]==["elapsed_s"],"DS8 conversion semantics")
    require(inp["files"]=={k:h for k,h in cur["files"].items() if k.startswith("sensors/") or k=="calibration.json"}
            and all(inp[k]==cur[k] for k in ("roles","observation","topic_inventory")) and cur["reference_evaluation_only"] is True,"DS8 i2nav consumer payload")
    require(all(compat[k] is True for k in ("ds4_exact_semantic_conversion","ds4_source_receipt_equal","historical_b2_core_payload_equal","local_publish","warm_restore","verified_payload","reference_excluded"))
            and all(compat[k] is False for k in ("historical_b2_full_payload_equal","historical_b2_recovery","provider_called_on_restore","promotion","runtime_admission")),"DS8 i2nav compatibility gate")
    exe=i("execution-receipt");a=i("association_audit");rt=i("runtime");g=i("gates");eval_=i("evaluation")
    require((exe["dataset"],exe["sequence"],exe["contract_key"])==(p["dataset"],p["sequence"],p["contract_key"])
            and all(exe[k] is True for k in ("association_pass","evaluation_pass","replay_pass","heading_locked","ds4_exact_semantic_conversion","historical_b2_core_payload_equal"))
            and all(exe[k] is False for k in ("historical_b2_full_payload_equal","historical_b2_recovery","runtime_admission","promotion"))
            and exe["exact_callbacks"] is None,"DS8 i2nav runtime scope")
    require(set(g)==GATES and all(v is True for v in g.values()) and rt["mode"]=="full" and rt["rate"]==1 and rt["monitor_received"]==exe["monitor_received"]
            and rt["monitor_received"]["imu"]==rt["expected_imu"]==248858 and rt["monitor_received"]["gnss"]==rt["expected_gnss"]==1244,"DS8 i2nav monitor/gates")
    require(a["association_pass"] is True and a["association_rejects"]==0 and a["max_abs_buffered_dt_s"]<=.0250001
            and a["counts"]=={"LioAbsolute:buffered":exe["lio_submitted"],"OEM7_position:buffered":exe["gnss_submitted"]},"DS8 i2nav factor association")
    require((root/str(I2)/"evidence/i2nav-ds8/isolation.txt").read_text().startswith("PASS:")
            and eval_["reference_sha256"]==old["files"]["reference/truth_mid360_enu_flu.tum"] and eval_["scope"]==exe["reference_scope"],"DS8 i2nav evaluator isolation")
    m=eval_["metrics"];require(m["status"]=="diagnostic" and m["common_samples"]==11739 and all(math.isfinite(m[k]["all"]["rmse_m"]) for k in ("pure_lio_initial_20s_yaw","hf_initial_20s_yaw")),"DS8 i2nav diagnostic metrics")
    row=dict(dataset=p["dataset"],sequence=p["sequence"],status="verified_compatibility_replay",contract_key=p["contract_key"],adapter="i2nav_compat",profile=PROFILE,runtime_admission=False,replay_pass=True,algorithm_revision=FROZEN,scope=exe["reference_scope"],historical_stamp_parity_claimed=False,gnss_buffered=exe["gnss_submitted"],lio_buffered=exe["lio_submitted"],evaluator_metrics=m,receipt_artifact=I2,case=dict(dataset=p["dataset"],sequence=p["sequence"],key=p["contract_key"],snapshot=FROZEN,adapter="i2nav_compat",id="i2nav-robot--building00",profile=PROFILE))
    return dict(schema_version=1,source_runs=RUNS,native=prior["native"]+[row],geometry=prior["geometry"],candidate=prior["candidate"],
                historical_b2_blocked=prior["blocked"],blocked=prior["blocked"],dispatch_verified={"native":1,"geometry":2},
                completed_jobs=9,passed_jobs=9,failed_jobs=0,generic_execution=False,promotion=False)

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("action",choices=("verify","native","geometry","candidate"));a=p.parse_args();r=verify();print(json.dumps(r if a.action=="verify" else r[a.action],indent=2))
