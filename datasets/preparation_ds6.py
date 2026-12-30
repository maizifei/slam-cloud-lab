"""Archive verification of actual DS6 outcomes; preparation is not generic admission."""
import argparse
import hashlib
import json
import math
import re
from pathlib import Path

from datasets.cli import ROOT, CATALOG, read, require, lookup
from datasets.preparation import verify_all
from datasets.preparation_ds5 import ASSETS, EVIDENCE as DS5
from datasets.asset_contract import validate as validate_asset

EVIDENCE = ROOT / "datasets/preparation/DS6"
HEAD = "6dae304d6dde08bdbeec8da92fae9bfe2aa96aed"
FROZEN = "042ed37914c387ba1b189786db3a2f1afbf44b94"
NATIVE = {
    ("rtk-slam", "construction_seq2"): (18285769971, 1105, 5863, "official causal sparse control-point score"),
    ("msn-de", "07_1128_outdoor_campus"): (18287232428, 281, 5902, "Conditional ENU antenna reference; RTK-only translation; not independent ground truth"),
}
GEOMETRY = {
    "d07": (18284253072, 1804373, 639744),
    "jeplo": (18284849513, 55522, 115681),
    "koide-outdoor": (18285825499, 1981707, 215533),
    "koide-indoor": (18285357351, 429894, 3301372),
}
MAG = {
    "campus_day_fwd_01": (18285046877, 12039, 240805, 1204, 1203),
    "circle_day_fwd_rev_06": (18285422695, 7631, 152603, 1288, 224),
}
FP = 18285877635
PLAN = 18285206390
CLOSEOUT = 18283943528
RUNS = {"native":52858001935, "geometry":52858001970, "candidate":52858001881, "evidence":52858001888}


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def verify(root=EVIDENCE):
    lock = read(root / "lock.json")
    require(lock["schema_version"] == 1 and lock["head"] == HEAD and lock["promotion"] is False, "DS6 archive lock invalid")
    expected = dict([(a[0], RUNS["native"]) for a in NATIVE.values()] +
                    [(a[0], RUNS["geometry"]) for a in GEOMETRY.values()] +
                    [(a[0], RUNS["candidate"]) for a in MAG.values()] +
                    [(FP, RUNS["candidate"]), (PLAN, RUNS["native"]), (CLOSEOUT, RUNS["evidence"])])
    require(set(lock["artifacts"]) == {str(x) for x in expected}, "DS6 artifact set mismatch")
    paths = set()
    for aid, a in lock["artifacts"].items():
        require(a["run"] == expected[int(aid)] and re.fullmatch("[0-9a-f]{64}", a["zip_sha256"]), "DS6 artifact identity")
        for name, digest in a["members"].items():
            p = root / aid / name
            require(p.resolve().is_relative_to(root.resolve()) and p.is_file() and not p.is_symlink() and sha(p) == digest,
                    "DS6 member hash mismatch: " + name)
            paths.add(p)
    require(paths == {p for p in root.rglob("*") if p.is_file()} - {root/"lock.json"}, "unexpected DS6 member")
    def get(aid, name):
        return read(root / str(aid) / name)

    previous = verify_all()
    require(get(CLOSEOUT, "preparation.json") == previous and get(CLOSEOUT, "cases.json") == previous["cases"],
            "DS6-B unified preparation mismatch")
    plan = get(PLAN, "ds6-runtime-plan.json")
    require(plan["experiment_id"] == "DS6-A" and plan["explicit_reviewed_replay"] is True
            and plan["generic_execution"] is False and plan["promotion"] is False
            and plan["plan"] == get(PLAN, "resolved-plan.json"), "DS6 native review scope mismatch")
    require(plan["plan"]["algorithm_revision"] == FROZEN and plan["plan"]["rate"] == 1 and plan["plan"]["promotion"] is False
            and plan["plan"]["fusion_profile"] == "lio-gnss-hf-legacy-c00", "DS6 runtime profile changed")
    cases = {(c["dataset"],c["sequence"]):c for c in plan["plan"]["cases"]}
    require(set(cases) == set(NATIVE) and len(plan["plan"]["cases"]) == 2, "DS6 native cases mismatch")
    prep = {(r["dataset"],r["sequence"]):r for r in previous["cases"]}
    native = []
    for k, (aid, ngnss, nlio, scope) in NATIVE.items():
        d,s = k; c = cases[k]
        def n(name): return get(aid,"evidence/native/"+name+".json")
        result, run, comp = n("ds6-runtime-receipt"), n("execution-receipt"), n("comparison")
        pub, rest, cache, inputs = n("ds6-publish-check"), n("ds6-restore-check"), n("cache-receipt"), n("input-manifest")
        manifest, delivery, assoc, eval_ = n("data-evidence/bundle-manifest"), n("sensor_delivery_audit"), n("association_audit"), n("evaluation")
        key = c["key"]
        require(prep[k]["contract_key"] == key and prep[k]["bundle_pass"] is True and prep[k]["runtime_admission"] is False, "DS6 prep mismatch")
        require(all((v["dataset"],v["sequence"],v["contract_key"]) == (d,s,key)
                    for v in (result,run,comp,pub,rest,inputs,manifest)), "DS6 native identity")
        require(result["scope"] == eval_["scope"] == scope and (eval_["dataset"],eval_["sequence"]) == k
                and result["experiment_id"] == "DS6-A" and result["native_frozen_revision"] == FROZEN
                and n("ds6-case-check")["case"] == c, "DS6 native evaluator/profile mismatch")
        require(all(result[f] is True for f in ("explicit_reviewed_replay","association_pass","evaluation_pass",
                    "historical_semantic_pass","reference_excluded_during_replay","replay_pass"))
                and all(result[f] is False for f in ("generic_execution","promotion")), "DS6 native result failed")
        require(all(run[f] is True for f in ("exact_callbacks","association_pass","heading_locked","replay_pass","evaluation_pass"))
                and run["accuracy_promotion"] is False and run["promotion"] is False, "DS6 runtime gate failed")
        require(comp["historical_header_stamps_pass"] is True and comp["historical_metadata_pass"] is True
                and comp["promotion"] is False, "DS6 historical semantics failed")
        require(all(v["prepared_contract_match"] is True and v["generic_execution"] is False and v["promotion"] is False for v in (pub,rest))
                and rest["reference_excluded"] is True and pub["prepared_db_bytes_match"] == rest["prepared_db_bytes_match"],
                "DS6 native source parity failed")
        if d == "msn-de":
            require(pub["prepared_db_bytes_match"] is True and comp["historical_db_bytes_pass"] is True, "MSN byte parity failed")
        require(cache["contract_key"] == key and all(cache[f] is True for f in ("cold_publish","warm_restore","verified_payload","reference_excluded"))
                and cache["provider_called_on_restore"] is False and cache["scope"] == "runner-local", "DS6 CAS gate failed")
        require(inputs["files"] == {p:h for p,h in manifest["files"].items() if p.startswith("sensors/") or p == "calibration.json"}
                and all(inputs[f] == manifest[f] for f in ("roles","observation","topic_inventory"))
                and manifest["reference_evaluation_only"] is True and
                {t:v["count"] for t,v in inputs["topic_inventory"].items()} == prep[k]["topic_counts"], "DS6 consumer payload mismatch")
        require(delivery["all_pass"] is True and set(delivery["expected"]) == {"imu","lidar","gnss"}
                and all(delivery["expected"][r]["count"] == prep[k]["topic_counts"][t] for r,t in inputs["roles"].items()), "DS6 delivery expectations mismatch")
        callbacks = delivery["variants"]["C00"]
        for role, base_role in (("imu","imu"),("lio_imu","imu"),("lio_lidar","lidar"),("gnss","gnss")):
            cb = callbacks[role]
            require(cb["pass_exact"] is True and cb["monotonic"] is True and cb["first_mismatch"] is None
                    and cb["received"] == cb["expected"] == delivery["expected"][base_role]["count"], "DS6 exact callback mismatch")
        require(callbacks["startup"]["pass_exact"] is True and not assoc["rejected"] and not assoc["buffered_outside_25ms"],
                "DS6 startup or association fail")
        for name,count in (("GNSS_fixed",ngnss),("LioAbsolute",nlio)):
            require(assoc["counts"][name] == {"association_rejected":0,"buffer_rejected":0,"buffered":count},
                    "DS6 association receipt mismatch")
        require(run["lio_submitted"] == nlio and assoc["graph_state_count"] > 0
                and (root/str(aid)/"evidence/native/isolation.txt").read_text().startswith("PASS:"),
                "DS6 runtime isolation/count fail")
        metrics = eval_["metrics"] if d=="rtk-slam" else {"reference":eval_["reference"],"fixed_reference":eval_["fixed_reference"]}
        if d=="rtk-slam":
            require(metrics["matched"] == metrics["total_checkpoints"] == 16 and math.isfinite(metrics["rmse_3d"]), "invalid control point score")
        else:
            require(metrics["reference"]["n"]==560 and metrics["fixed_reference"]["n"]==326
                    and all(math.isfinite(x["rmse_3d"]) for x in metrics.values()), "invalid conditional score")
        native.append(dict(dataset=d,sequence=s,status="verified_frozen_replay",contract_key=key,scope=scope,
                           replay_pass=True, runtime_admission=False, algorithm_revision=FROZEN,
                           gnss_buffered=ngnss,lio_buffered=nlio,prepared_db_bytes_match=pub["prepared_db_bytes_match"],
                           evaluator_metrics=metrics, receipt_artifact=aid))

    geometry = []
    asset_lock = read(ROOT/"datasets/preparation/asset-lock.json")["assets"]
    for mode,(aid,nmap,nquery) in GEOMETRY.items():
        g = get(aid,"geometry-consumer.json")
        oldaid,d,seq,mapseq,count,labels = ASSETS[mode]
        old = read(DS5/str(oldaid)/"asset-handoff.json")
        view = validate_asset(old["manifest"])
        require((g["mode"],g["dataset"],g["query_session"],g["map_session"],g["query_count"]) ==
                (mode,d,seq,mapseq,count), "DS6 geometry identity")
        require((g["source_geometry_artifact_id"],g["source_geometry_sha256"]) ==
                (asset_lock[mode]["geometry"]["id"],asset_lock[mode]["geometry"]["sha256"]), "DS6 frozen geometry source drift")
        require(all(g[f] is True for f in ("artifact_hashes_verified","unprivileged_geometry_decode",
                    "reference_excluded","read_only_boundary_verified")) and all(g[f] is False for f in (
                    "registration_ready","algorithm_execution","formal_accuracy","promotion"))
                and g["frame_status"]==g["independence"]=="unverified", "DS6 geometry gate failed")
        rows = g["geometry"]
        require(len(rows) == count+1 and {(p["role"],p["path"]) for p in rows} ==
                {(p["role"],p["path"]) for p in view["consumer"]}, "DS6 geometry members differ")
        require(all(p["finite_xyz"] is True and p["nonconstant_axes"] >= 2 and p["points"] > 0 for p in rows)
                and sum(p["points"] for p in rows if p["role"]=="map")==nmap
                and sum(p["points"] for p in rows if p["role"]=="query")==nquery, "DS6 geometry invalid")
        geometry.append(dict(dataset=d,sequence=seq,mode=mode,map_session=mapseq,query_count=count,
                             labeled_or_hypothesis_count=labels,map_points=nmap,query_points=nquery,scope=g["scope"],
                             status="verified_geometry_consumer",runtime_admission=False,receipt_artifact=aid))
    candidate = []
    for seq,(aid,nl,ni,ng,nv) in MAG.items():
        r = get(aid,"receipt.json")
        b,m = r["bundle"],r["consumer_manifest"]
        counts = {"/livox/lidar":nl,"/livox/imu":ni,"/ublox_gps_node/fix":ng}
        require((r["dataset"],r["sequence"],r["snapshot"]) == ("mag4d",seq,"952f537ce5113e52831050d87b30f15d50e5c0fe")
                and all(r[f] is True for f in ("source_verified","data_preparation_pass","source_structure_pass","reference_evaluation_only")), "MAG4D candidate identity")
        require(all(r[f] is False for f in ("generic_execution","promotion","runtime_admission","algorithm_build","formal_accuracy",
                  "gnss_lever_arm_verified","reference_frame_verified","raw_gnss_rtk","raw_positions_exported")), "MAG4D candidate scope changed")
        require(all(b[f] is True for f in ("common_verifier_pass","cold_publish","warm_restore","consumer_view_pass",
                   "reference_excluded","runner_isolation_verified")) and b["calibration_verified"] is False and b["promotion"] is False,
                "MAG4D candidate isolation failed")
        require(r["topic_counts"] == counts == {t:x["count"] for t,x in b["topic_inventory"].items()}
                and r["valid_gnss"] == nv and r["imu_scale_candidate"] == 9.80665, "MAG4D candidate counts")
        require((m["dataset"],m["sequence"],m["contract_key"]) == ("mag4d",seq,b["contract_key"])
                and m["topic_inventory"] == b["topic_inventory"] and m["files"] == b["consumer_files"]
                and all(p.startswith("sensors/") or p=="calibration.json" for p in m["files"])
                and m["observation"]["gnss_rtk"] is False, "MAG4D consumer mismatch")
        candidate.append(dict(dataset="mag4d",sequence=seq,status="verified_candidate_bundle",source_verified=True,
                              data_preparation_pass=True, runtime_admission=False,topic_counts=counts,valid_gnss=nv,
                              contract_key=b["contract_key"],scope=r["scope"],raw_gnss_rtk=False,receipt_artifact=aid))
    fp = get(FP,"receipt.json")
    _,fs = lookup(read(CATALOG),"fpv2","ugv_transition00")
    require((fp["dataset"],fp["sequence"],fp["snapshot"])==("fpv2",fs["id"],"e2d34052d1635bdd85e3ab56ee057765920c01b7")
            and fp["source_verified"] is True and fp["data_preparation_pass"] is False
            and all(fp[f] is False for f in ("generic_execution","promotion","runtime_admission","algorithm_build",
                    "formal_accuracy","gnss_lever_arm_verified","reference_frame_verified")), "FPV2 failure receipt changed")
    require(all(fp["source_lock"][k]==fs["source_file"][k] for k in ("path","bytes","sha256","md5"))
            and all(fp["candidate_summary"][side]["fixed_candidate_count"]==n for side,n in (("left",159),("right",209))),
            "FPV2 source/quality mismatch")
    candidate.append(dict(dataset="fpv2",sequence=fs["id"],status="qualification_failed",source_verified=True,
                          data_preparation_pass=False,runtime_admission=False,receipt_artifact=FP,
                          failure="historical first/last GNSS transport timestamp coverage mismatch",
                          fixed_candidate_counts={"left":159,"right":209}))
    return dict(schema_version=1, source_runs=RUNS, native=native,geometry=geometry,candidate=candidate,
                completed_jobs=12,passed_jobs=11,failed_jobs=1,generic_execution=False,promotion=False)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("action",choices=("verify","native","geometry","candidate"))
    a=p.parse_args()
    r=verify()
    print(json.dumps(r if a.action=="verify" else r[a.action],indent=2))


if __name__=="__main__":
    main()
