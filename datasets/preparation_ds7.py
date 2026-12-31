"""Verify archived DS7 outcomes and expose the scoped replay/geometry qualification set."""
import argparse
import hashlib
import json
import math
import re
from datasets.cli import ROOT, CATALOG, LEGACY, read, require
from datasets.preparation import verify_all
from datasets.preparation_ds6 import verify as verify_ds6, EVIDENCE as DS6, FROZEN
from datasets.preparation_ds5 import EVIDENCE as DS5, CASES
from datasets.benchmark import prepare_plan, REQUEST as BENCHMARK_REQUEST

EVIDENCE = ROOT / "datasets/preparation/DS7"
HEAD = "c28d6f5c42bbdf35fa5ce95d753cd873e4894950"
NATIVE = {
    ("rtk-slam","construction_seq1"): (18289089814, 1651, 7271, 16),
    ("rtk-slam","stadtgarten_seq1"): (18291382373, 8225, 15778, 36),
    ("msn-de","06_1128_outdoor_campus"): (18289542944, 287, 6279, 582),
}
PROFILE = "lio-gnss-hf-legacy-c00-ds5-archive-replay"
PLAN, OUTCOMES, BENCHMARK, FP = 18287981992, 18288335737, 18287627186, 18288981163
RUNS = {"native":52864935651,"closeout":52864935648,"benchmark":52864935695,"fpv2":52864935663}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def verify(root=EVIDENCE):
    lock = read(root/"lock.json")
    require(lock["schema_version"]==1 and lock["head"]==HEAD and lock["promotion"] is False, "DS7 archive lock")
    expected = {str(v[0]):RUNS["native"] for v in NATIVE.values()}
    expected.update({str(PLAN):RUNS["native"],str(OUTCOMES):RUNS["closeout"],str(BENCHMARK):RUNS["benchmark"],str(FP):RUNS["fpv2"]})
    require(set(lock["artifacts"])==set(expected),"DS7 artifact set mismatch")
    members=set()
    for aid,a in lock["artifacts"].items():
        require(a["run"]==expected[aid] and re.fullmatch("[0-9a-f]{64}",a["zip_sha256"]),"DS7 artifact identity")
        for name, digest in a["members"].items():
            p=root/aid/name
            require(p.resolve().is_relative_to(root.resolve()) and p.is_file() and not p.is_symlink() and sha(p)==digest,
                    "DS7 member hash mismatch: "+name)
            members.add(p)
    require(members=={p for p in root.rglob("*") if p.is_file()}-{root/"lock.json"},"unexpected DS7 members")
    def get(aid,name):return read(root/str(aid)/name)

    previous=verify_ds6()
    require(get(OUTCOMES,"ds6-outcomes.json")==previous,"DS7-B DS6 archive mismatch")
    require(get(BENCHMARK,"reviewed-benchmark-plan.json")==prepare_plan(read(BENCHMARK_REQUEST),read(CATALOG),read(LEGACY),previous),
            "DS7-C benchmark plan mismatch")
    plan=get(PLAN,"resolved-plan.json")
    require(plan["experiment_id"]=="DS7-A" and plan["fusion_profile"]==PROFILE and plan["rate"]==1 and plan["algorithm_revision"]==FROZEN
            and all(plan[f] is True for f in ("explicit_reviewed_replay","archive_semantic_parity_required","msn_db_byte_parity_required"))
            and all(plan[f] is False for f in ("rtk_db_byte_parity_required","historical_stamp_parity_claimed","generic_execution","promotion")),
            "DS7 reviewed replay scope mismatch")
    cases={(x["dataset"],x["sequence"]):x for x in plan["cases"]}
    require(set(cases)==set(NATIVE) and len(plan["cases"])==len(NATIVE),"DS7 native cases mismatch")
    blocked=plan["blocked"]
    require(len(blocked)==1 and blocked[0]["dataset"]=="i2nav-robot" and blocked[0]["sequence"]=="building00"
            and set(blocked[0]["changed_payload"])=={"conversion.json"} and blocked[0]["runtime_scheduled"] is False,
            "DS7 blocker changed")
    prep={(x["dataset"],x["sequence"]):x for x in verify_all()["cases"]}
    native=[]
    previous_plan=read(DS6/"18285206390/ds6-runtime-plan.json")["plan"]
    for row in previous["native"]:
        k=(row["dataset"],row["sequence"])
        match=[x for x in previous_plan["cases"] if (x["dataset"],x["sequence"])==k]
        require(len(match)==1 and match[0]["key"]==row["contract_key"],"DS6 native adapter case mismatch")
        native.append(dict(row,adapter="runtime_native",case=match[0],profile=previous_plan["fusion_profile"],historical_stamp_parity_claimed=True))
    for k,(aid,gnss_count,lio_count,nscore) in NATIVE.items():
        d,s=k;c=cases[k];key=c["key"]
        def n(name):return get(aid,"evidence/native/"+name+".json")
        rec,exe,comp,pub,rest,inp = [n(x) for x in ("ds7-runtime-receipt","execution-receipt","comparison","ds7-publish-check","ds7-restore-check","input-manifest")]
        cur,delivery,assoc,eval_,cache=[n(x) for x in ("data-evidence/bundle-manifest","sensor_delivery_audit","association_audit","evaluation","cache-receipt")]
        require(prep[k]["contract_key"]==key and prep[k]["bundle_pass"] is True and prep[k]["consumer_handoff_verified"] is True
                and prep[k]["runtime_admission"] is False, "DS7 preparation mismatch")
        require(all((v["dataset"],v["sequence"],v["contract_key"])==(d,s,key) for v in (rec,exe,comp,pub,rest,inp,cur)), "DS7 native receipt identity")
        require(rec["experiment_id"]=="DS7-A" and rec["fusion_profile"]==PROFILE and rec["native_frozen_revision"]==FROZEN
                and rec["evaluation_scope"]==eval_["scope"] and (eval_["dataset"],eval_["sequence"])==k
                and n("ds7-case-check")["case"]==c, "DS7 profile/evaluator mismatch")
        require(all(rec[f] is True for f in ("explicit_reviewed_replay","replay_pass","evaluation_pass","association_pass","exact_callbacks",
                  "prepared_semantic_parity","reference_excluded_during_replay")) and all(rec[f] is False for f in (
                  "generic_execution","promotion","historical_stamp_parity_claimed")), "DS7 replay gate failed")
        require(all(exe[f] is True for f in ("exact_callbacks","association_pass","heading_locked","replay_pass","evaluation_pass"))
                and exe["accuracy_promotion"] is False and exe["promotion"] is False, "DS7 original runtime gate failed")
        require(comp["expected_from_verified_current_db"] is True and comp["ds5_archive_semantic_parity_pass"] is True
                and comp["historical_stamp_parity_claimed"] is False and comp["promotion"] is False
                and all(comp[f] is None for f in ("historical_header_stamps_pass","historical_metadata_pass","historical_db_bytes_pass")),
                "DS7 historical parity misrepresented")
        old=read(DS5/str(CASES[k])/"legacy/data-evidence/bundle-manifest.json")
        require({p:v for p,v in cur.items() if p!="files"}=={p:v for p,v in old.items() if p!="files"}
                and cur["files"].keys()==old["files"].keys(), "DS7 archived bundle metadata mismatch")
        dbs=[p for p in old["files"] if p.startswith("sensors/") and p.endswith(".db3")]
        require(len(dbs)==1,"DS7 DB member mismatch")
        db=dbs[0]; changed={p for p in old["files"] if cur["files"][p]!=old["files"][p]}
        require(changed <= ({db} if d=="rtk-slam" else set()), "DS7 byte difference outside RTK DB")
        same=not changed
        for x in (pub,rest,rec):
            require(x["archive_db_sha256"]==old["files"][db] and x["current_db_sha256"]==cur["files"][db]
                    and x["archive_db_bytes_match"]==same and x["prepared_semantic_parity"] is True
                    and x["promotion"] is False,"DS7 CAS DB parity mismatch")
        require(rest["reference_excluded"] is True and comp["current_db_sha256"]==cur["files"][db]
                and cache["contract_key"]==key and cache["provider_called_on_restore"] is False
                and all(cache[f] is True for f in ("cold_publish","warm_restore","verified_payload","reference_excluded"))
                and cache["scope"]=="runner-local","DS7 CAS isolation fail")
        require(inp["files"]=={p:h for p,h in cur["files"].items() if p.startswith("sensors/") or p=="calibration.json"}
                and all(inp[f]==cur[f] for f in ("roles","observation","topic_inventory"))
                and cur["reference_evaluation_only"] is True,"DS7 consumer reference leak")
        require(delivery["all_pass"] is True and delivery["expected"]==comp["expected_header_stamps"]
                and all(delivery["expected"][r]["count"]==prep[k]["topic_counts"][t] for r,t in inp["roles"].items()),"DS7 callback expectation mismatch")
        cb=delivery["variants"]["C00"]
        for role,base in (("imu","imu"),("lio_imu","imu"),("lio_lidar","lidar"),("gnss","gnss")):
            a=cb[role]
            require(a["pass_exact"] is True and a["monotonic"] is True and a["first_mismatch"] is None
                    and a["received"]==a["expected"]==delivery["expected"][base]["count"],"DS7 exact callback failure")
        require(cb["startup"]["pass_exact"] is True and not assoc["rejected"] and not assoc["buffered_outside_25ms"]
                and assoc["graph_state_count"]>0,"DS7 startup/association failure")
        for name,count in (("GNSS_fixed",gnss_count),("LioAbsolute",lio_count)):
            require(assoc["counts"][name]=={"association_rejected":0,"buffer_rejected":0,"buffered":count},"DS7 factor count mismatch")
        require(exe["lio_submitted"]==lio_count and (root/str(aid)/"evidence/native/isolation.txt").read_text().startswith("PASS:"),
                "DS7 runtime isolation missing")
        metrics=eval_["metrics"] if d=="rtk-slam" else {"reference":eval_["reference"],"fixed_reference":eval_["fixed_reference"]}
        if d=="rtk-slam":
            require(metrics["matched"]==metrics["total_checkpoints"]==nscore and math.isfinite(metrics["rmse_3d"])
                    and eval_["reference_sha256"]==old["files"]["reference/control_points.csv"],"DS7 sparse score mismatch")
        else:
            require(metrics["reference"]["n"]==nscore and metrics["fixed_reference"]["n"]==326
                    and all(math.isfinite(x["rmse_3d"]) for x in metrics.values()),"DS7 conditional score mismatch")
        native.append(dict(dataset=d,sequence=s,status="verified_frozen_replay",contract_key=key,scope=eval_["scope"],
                           runtime_admission=False,replay_pass=True,algorithm_revision=FROZEN,adapter="runtime_extension",
                           case=c,profile=PROFILE,historical_stamp_parity_claimed=False,prepared_db_bytes_match=same,
                           gnss_buffered=gnss_count,lio_buffered=lio_count,evaluator_metrics=metrics,receipt_artifact=aid))

    cand=get(FP,"receipt.json"); history=get(FP,"history-reconciliation.json")
    fix=read(ROOT/"datasets/fpv2-transport-r1.json")
    failure=[x for x in previous["candidate"] if x["dataset"]=="fpv2"]
    require(len(failure)==1 and failure[0]["status"]=="qualification_failed" and failure[0]["runtime_admission"] is False,
            "FPV2 predecessor status lost")
    require(cand["data_preparation_pass"] is True and cand["source_evidence"]=="fresh_cold_decode" and cand["historical_fixture_pass"] is False
            and history["data_preparation_pass"] is False and history["source_evidence"]=="historical_artifact"
            and history["historical_fixture_pass"] is True and history["historical_artifact_members_verified"] is True,"FPV2 fresh/history distinction")
    for r in (cand,history):
        require((r["dataset"],r["sequence"],r["snapshot"])==("fpv2","ugv_transition00",fix["snapshot"]) and r["source_verified"] is True
                and r["reconciliation_lock_sha256"]==sha(ROOT/"datasets/fpv2-transport-r1.json")
                and all(r[f] is False for f in ("generic_execution","promotion","runtime_admission","algorithm_build","formal_accuracy",
                      "gnss_lever_arm_verified","reference_frame_verified","quality_time_semantics_verified","hardware_sync_verified","raw_positions_exported")),
                "FPV2 candidate scope changed")
        for side, l in fix["sides"].items():
            x=r["gnss_transport"][side]
            require(x["accepted"]==l["accepted"] and x["covariance_spd"] is True and x["historical_byte_parity"] is True
                    and x["exact_original_endpoint_parity"] is True and x["transport_sha256"]==x["historical_sha256"]==l["payload_sha256"]
                    and x["first_stamp_ns"]==l["exact_first_stamp_ns"] and x["last_stamp_ns"]==l["exact_last_stamp_ns"]
                    and isinstance(x["first_stamp_ns"],str) and isinstance(x["last_stamp_ns"],str),"FPV2 exact endpoint or payload mismatch")
    oldfp=read(DS6/"18285877635/receipt.json")
    require(all(cand[f]==history[f]==oldfp[f] for f in ("source_lock","native_bag","decoded_counts","candidate_summary",
                "quality_history_run","transport_history_run")),"FPV2 prior source/quality ledger changed")
    candidates=[r for r in previous["candidate"] if r["dataset"]!="fpv2"]
    candidates.append(dict(dataset="fpv2",sequence="ugv_transition00",status="verified_gnss_candidate",source_verified=True,
                           data_preparation_pass=True,runtime_admission=False,receipt_artifact=FP,prior_failure_artifact=failure[0]["receipt_artifact"],
                           scope=cand["scope"],fixed_candidate_counts={s:v["accepted"] for s,v in cand["gnss_transport"].items()}))
    require(len(native)==5 and len({(r["dataset"],r["sequence"]) for r in native})==5,"DS7 combined reviewed route count")
    return dict(schema_version=1,source_runs=RUNS,native=native,geometry=previous["geometry"],candidate=candidates,
                blocked=blocked,completed_jobs=8,passed_jobs=8,failed_jobs=0,generic_execution=False,promotion=False)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("action",choices=("verify","native","geometry","candidate"))
    a=p.parse_args();result=verify();print(json.dumps(result if a.action=="verify" else result[a.action],indent=2))
