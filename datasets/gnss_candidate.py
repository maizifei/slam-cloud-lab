"""Explicit DS6 GNSS preparation diagnostics; never admit a generic or formal runtime."""
import argparse
import hashlib
import json
import os
import pathlib
import subprocess
import sys
import tempfile

# Support direct execution from a pinned checkout by the private-acquisition user.
ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from datasets.cli import CATALOG, LEGACY, lookup, read, require, validate

PINS = {
    "fpv2": "e2d34052d1635bdd85e3ab56ee057765920c01b7",
    "mag4d": "952f537ce5113e52831050d87b30f15d50e5c0fe",
}
CASES = {"fpv2": ("ugv_transition00",),
         "mag4d": ("campus_day_fwd_01", "circle_day_fwd_rev_06")}
MAG_COUNTS = {
    "campus_day_fwd_01": (12039, 240805, 1204, 1203),
    "circle_day_fwd_rev_06": (7631, 152603, 1288, 224),
}
MAG_TOPICS = ("/livox/lidar", "/livox/imu", "/ublox_gps_node/fix")
FPV2_RECONCILIATION = ROOT / "datasets/fpv2-transport-r1.json"
# Exact campus pose lock reviewed in the pinned V2-MAG4D-M8-A workflow.
MAG_CAMPUS_POSE = dict(path="poses/campus_day_fwd_01.csv", bytes=1814259,
                       md5="49171e01601a391cb6e8fb543cb4d132",
                       sha256="b2c57ada9924ad3a58643b8cce9fd22608ec2c336fdf6a7579ac61b648ccbcf2")


def base(dataset, sequence, pinned):
    require(dataset in CASES and sequence in CASES[dataset], "unreviewed candidate")
    registry = read(CATALOG)
    validate(registry, read(LEGACY))
    d, s = lookup(registry, dataset, sequence)
    require(s["id"] == sequence and d["provider"] == "gdrive-rclone",
            "candidate registry/provider mismatch")
    require(s["bundle_route"] is None and "lio_gnss_hf" in s["tracks"],
            "candidate policy drift")
    actual = subprocess.check_output(
        ["git", "-c", "safe.directory=" + str(pinned), "-C", str(pinned), "rev-parse", "HEAD"], text=True).strip()
    require(actual == PINS[dataset], "candidate checkout not pinned")
    return dict(schema_version=1, experiment="DS6-D", dataset=dataset,
                sequence=sequence, snapshot=actual, source_verified=False,
                data_preparation_pass=False, generic_execution=False, promotion=False,
                runtime_admission=False, algorithm_build=False, formal_accuracy=False,
                gnss_lever_arm_verified=False, reference_frame_verified=False)


def save(path, result):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


def fpv2_reconciliation(pinned, seq, transport):
    """Reconcile only the proven historical receipt decimal projection; never retime data."""
    lock = read(FPV2_RECONCILIATION)
    require(lock["schema_version"] == 1 and lock["dataset"] == "fpv2" and
            lock["sequence"] == seq and lock["snapshot"] == PINS["fpv2"] and
            lock["promotion"] is False, "FPV2 historical reconciliation scope mismatch")
    file = lock["frozen_receipt"]
    require(file["path"] == "v2/data/fpv2/c6-f2a1-receipt.json", "unexpected FPV2 frozen receipt")
    raw = (pinned / file["path"]).read_bytes()
    require(hashlib.sha256(raw).hexdigest() == file["sha256"] and
            hashlib.sha1(b"blob " + str(len(raw)).encode() + b"\0" + raw).hexdigest() ==
            file["blob_sha"], "FPV2 frozen receipt changed")
    a = lock["historical_artifacts"]["transport"]
    require(transport["source_run"] == a["run_id"] and
            {"id": a["artifact_id"], "name": a["name"], "digest": "sha256:" + a["zip_sha256"]}
            in transport["artifacts"], "FPV2 history artifact identity changed")
    for side in ("left", "right"):
        l = lock["sides"][side]
        h = transport["sequences"][seq][side]
        require(h["accepted"] == h["input"] == l["accepted"] and
                h["sha256"] == l["payload_sha256"] ==
                a["members"][seq + "-" + side + ".json"], "FPV2 history payload lock drift")
        for pos in ("first", "last"):
            exact, frozen = l["exact_" + pos + "_stamp_ns"], l["frozen_" + pos + "_stamp_ns"]
            require(type(exact) is str and exact.isdecimal() and
                    type(frozen) is str and frozen.isdecimal(), "FPV2 nanoseconds not exact strings")
            require(int(frozen) == h[pos + "_stamp_ns"] and
                    int(exact) - int(frozen) == l["exact_minus_frozen_" + pos + "_ns"] and
                    float(int(exact)) == float(int(frozen)), "FPV2 historical decimal projection mismatch")
    return lock


def audit_fpv2_history(pinned, seq, out, quality_dir, transport_dir):
    """Verify exact retained artifact member bytes, then replay the historical rows locally."""
    history = read(pinned / "v2/data/fpv2/c6-f2a1-receipt.json")
    lock = fpv2_reconciliation(pinned, seq, history)
    for name, root in (("quality", quality_dir), ("transport", transport_dir)):
        members = lock["historical_artifacts"][name]["members"]
        for member, digest in members.items():
            path = root / member
            require(path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == digest,
                    "FPV2 historical artifact member mismatch: " + member)
    qualification = read(transport_dir / "qualification.json")
    require(qualification["formal_admission"] is False, "historical artifact admission changed")
    for side in ("left", "right"):
        l = lock["sides"][side]
        h = qualification["sequences"][seq][side]
        rows = read(transport_dir / (seq + "-" + side + ".json"))
        raw = read(quality_dir / (side + "-fixed-candidate.json"))
        require(len(raw) == len(rows) == h["accepted"] == l["accepted"] and
                h["sha256"] == l["payload_sha256"], "FPV2 authoritative artifact count mismatch")
        for pos, index in (("first", 0), ("last", -1)):
            require(str(raw[index]["stamp_ns"]) == str(rows[index]["stamp_ns"]) ==
                    str(h[pos + "_stamp_ns"]) == l["exact_" + pos + "_stamp_ns"],
                    "FPV2 original artifact endpoint mismatch")
    fpv2(pinned, seq, out, evidence=quality_dir)
    result = read(out)
    require(result["historical_fixture_pass"] is True and result["data_preparation_pass"] is False,
            "FPV2 historical evidence mislabeled as fresh")
    result["historical_artifact_members_verified"] = True
    save(out, result)


def fpv2(pinned, seq, out, evidence=None):
    import numpy as np

    result = base("fpv2", seq, pinned)
    data = pinned / "v2/data/fpv2"
    historical_fixture = evidence is not None
    evidence = pinned / "c6-evidence" if evidence is None else evidence
    result["experiment"] = "DS6-D-FPV2-R1"
    result["source_evidence"] = "historical_artifact" if historical_fixture else "fresh_cold_decode"
    q = read(evidence / "qualification.json")
    require(q["sequence"] == seq and q["discovery_pass"] is True and
            q["payload_verified"] is True and q["executable"] is False and
            q["stage"] == "complete", "FPV2 source or decode incomplete")
    d, s = lookup(read(CATALOG), "fpv2", seq)
    lock = s["source_file"]
    require(all(q["source_lock"][k] == lock[k] for k in
                ("path", "bytes", "sha256", "md5")), "FPV2 catalog source lock drift")
    require(len(q["bags"]) == 1, "FPV2 one native bag expected")
    bag = q["bags"][0]
    native = read(data / "c6-d1-locks.json")["bags"][seq]
    require(all(bag[k] == native[k] for k in ("path", "bytes", "sha256")),
            "FPV2 native bag identity mismatch")
    audit = bag["audit"]
    require(audit["semantic_admission"] is False, "FPV2 unexpected semantic admission")
    count_by_topic = {t["topic"]: t["count"] for t in native["topics"]}
    # Validate the decoder's exact selected topic counts and require both quality streams.
    topics = {k: x["actual"] for k, x in q["decoded_counts"].items()}
    require(all(x["actual"] == x["expected"] == count_by_topic[k]
                for k, x in q["decoded_counts"].items()), "FPV2 decoded counts mismatch")
    for side in ("left", "right"):
        for stream in ("fix", "fix_info"):
            require(topics["/3dm_ins/gnss_" + side + "/" + stream] == 984,
                    "FPV2 missing fix or quality stream")
    history = read(data / "c6-f1br1-receipt.json")
    require(history["admitted"] is False and audit["candidate_summary"] ==
            history["sequences"][seq], "FPV2 historical GNSS quality ledger drift")
    transport = read(data / "c6-f2a1-receipt.json")
    require(transport["formal_admission"] is False, "FPV2 historical scope drift")
    reconciliation = fpv2_reconciliation(pinned, seq, transport)
    result["reconciliation_lock_sha256"] = hashlib.sha256(FPV2_RECONCILIATION.read_bytes()).hexdigest()
    result.update(source_verified=True, native_bag={k: native[k] for k in
                  ("path", "bytes", "sha256")}, source_lock={k: lock[k] for k in
                  ("path", "bytes", "sha256", "md5")}, decoded_counts=topics,
                  candidate_summary=audit["candidate_summary"],
                  quality_history_run=history["source_run"],
                  transport_history_run=transport["source_run"])
    save(out, result)
    summaries = {}
    for side in ("left", "right"):
        rows = read(evidence / (side + "-fixed-candidate.json"))
        require(len(rows) == audit["candidate_summary"][side]["fixed_candidate_count"],
                "FPV2 extracted candidate count mismatch")
        accepted = []
        previous = None
        for r in rows:
            stamp = r["stamp_ns"]
            require(r["quality"] == 6 and r["association_clock"] == "record"
                    and (previous is None or previous < stamp),
                    "FPV2 quality marker or timestamp mismatch")
            previous = stamp
            c = np.asarray(r["covariance"], dtype=float).reshape(3, 3)
            require(np.isfinite(c).all() and np.allclose(c, c.T, atol=1e-10)
                    and np.min(np.linalg.eigvalsh(c)) > 0, "FPV2 covariance not SPD")
            accepted.append(dict(stamp_ns=stamp, latitude_deg=r["latitude"],
                                 longitude_deg=r["longitude"], altitude_m=r["altitude"],
                                 covariance_enu_m2=c.tolist(), sigma_enu_m=np.sqrt(np.diag(c)).tolist(),
                                 quality="fixed", quality_record_ns=r["quality_record_ns"]))
        h = transport["sequences"][seq][side]
        payload = json.dumps(accepted, indent=2).encode()
        digest = hashlib.sha256(payload).hexdigest()
        require(len(accepted) == h["accepted"] == h["input"] and h["rejected_covariance"] == 0,
                "FPV2 transport count mismatch")
        l = reconciliation["sides"][side]
        first, last = str(accepted[0]["stamp_ns"]), str(accepted[-1]["stamp_ns"])
        summaries[side] = dict(accepted=len(accepted), covariance_spd=True,
                               transport_sha256=digest, historical_sha256=h["sha256"],
                               historical_byte_parity=digest == h["sha256"],
                               first_stamp_ns=first, last_stamp_ns=last,
                               exact_original_endpoint_parity=(first == l["exact_first_stamp_ns"] and
                                                              last == l["exact_last_stamp_ns"]))
        # Save compact observed diagnostics even if the strict retry fails.
        result["gnss_transport"] = summaries
        save(out, result)
        require(summaries[side]["exact_original_endpoint_parity"], "FPV2 exact original endpoint mismatch")
        require(summaries[side]["historical_byte_parity"], "FPV2 original transport payload SHA mismatch")
    result.update(data_preparation_pass=not historical_fixture,
                  historical_fixture_pass=historical_fixture, gnss_transport=summaries,
                  scope="GNSS-only candidate preflight; no actual LiDAR/IMU conversion in this case",
                  quality_time_semantics_verified=False, hardware_sync_verified=False,
                  selected_side_candidate="right", raw_positions_exported=False)
    save(out, result)


def mag4d(pinned, seq, out):
    result = base("mag4d", seq, pinned)
    save(out, result)
    data = pinned / "v2/data"
    os.chdir(pinned)
    sys.path[:0] = [str(data / "plugins"), str(data / "mag4d")]
    import gdrive
    import gnss_bundle
    import sqlite_candidate
    import yaml

    r = read(data / "mag4d/expansion-lock.json")
    pose = "poses/" + seq + ".csv"
    refs = [x for x in read(data / "mag4d/reference-map-lock.json")["files"]
            if x["path"] == pose]
    if seq == "campus_day_fwd_01":
        require(not refs or refs == [MAG_CAMPUS_POSE], "campus pose lock drift")
        refs = [MAG_CAMPUS_POSE]
    require(len(refs) == 1, "MAG4D evaluator pose lock missing")
    locks = r["sequences"][seq] + refs

    def report(rows):
        result["source_files"] = list(rows)
        save(out, result)

    with tempfile.TemporaryDirectory(prefix="ds6-mag-private-") as d:
        tmp = pathlib.Path(d)
        paths = gdrive.acquire(r["source"], locks, tmp / "download",
                               os.environ.pop("RCLONE_SECRET"), report)
        require(set(paths) == {x["path"] for x in locks} and result["source_files"] == locks,
                "MAG4D source lock mismatch")
        result["source_verified"] = True
        save(out, result)
        bag = paths[f"bags/{seq}/{seq}_0.db3"]
        info = sqlite_candidate.inspect(bag)
        meta = yaml.safe_load(paths[f"bags/{seq}/metadata.yaml"].read_text())["rosbag2_bagfile_information"]
        expected = {x["topic_metadata"]["name"]: (x["topic_metadata"]["type"], x["message_count"])
                    for x in meta["topics_with_message_count"]}
        actual = {x["name"]: (x["type"], x["count"]) for x in info["topics"]}
        require(meta["storage_identifier"] == "sqlite3" and meta["message_count"] ==
                info["message_count"] and expected == actual, "MAG4D source metadata mismatch")
        result["source_structure_pass"] = True
        save(out, result)
        target = tmp / "build"
        b = gnss_bundle.build(bag, paths[pose], target, result["source_files"], seq)
        for k in ("common_verifier_pass", "cold_publish", "warm_restore",
                  "consumer_view_pass", "reference_excluded", "runner_isolation_verified"):
            require(b[k] is True, "MAG4D isolation or bundle failure: " + k)
        require(b["calibration_verified"] is False and b["promotion"] is False,
                "MAG4D candidate promotion forbidden")
        private_bundle = target / "store" / b["contract_key"]
        manifest = read(private_bundle / "bundle-manifest.json")
        conversion = read(private_bundle / "conversion.json")
        calib = read(private_bundle / "calibration.json")
        counts = dict(zip(MAG_TOPICS, MAG_COUNTS[seq][:3]))
        actual = {k: v["count"] for k, v in b["topic_inventory"].items()}
        require(counts == actual == conversion["counts"] == conversion["readback_counts"],
                "MAG4D normalized/readback counts drift")
        require(manifest["dataset"] == "mag4d" and manifest["sequence"] == seq and
                manifest["contract_key"] == b["contract_key"] and
                manifest["reference_evaluation_only"] is True and
                manifest["observation"]["gnss_rtk"] is False and
                calib["gnss_lever_arm_verified"] is False and calib["pose_frame_verified"] is False,
                "MAG4D candidate semantics drift")
        require(conversion["valid_gnss"] == MAG_COUNTS[seq][3] and
                conversion["calibration_verified"] is False and conversion["promotion"] is False,
                "MAG4D raw usable GNSS count or calibration drift")
        require(all(k.startswith("sensors/") or k == "calibration.json"
                    for k in b["consumer_files"]), "MAG4D unexpected consumer file")
        result.update(data_preparation_pass=True, bundle=b,
                      consumer_manifest=read(target / "view/input-manifest.json"),
                      topic_counts=actual, valid_gnss=conversion["valid_gnss"],
                      raw_gnss_rtk=False, scope="candidate LiDAR/IMU/raw GNSS bundle",
                      reference_evaluation_only=True, imu_scale_candidate=conversion["imu_scale"],
                      raw_positions_exported=False)
        save(out, result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("plan", "verify-fpv2", "audit-fpv2-history", "build-mag4d"))
    parser.add_argument("--dataset", required=True, choices=tuple(CASES))
    parser.add_argument("--sequence", required=True)
    parser.add_argument("--pinned", type=pathlib.Path, required=True)
    parser.add_argument("--out", type=pathlib.Path, required=True)
    parser.add_argument("--historical-quality", type=pathlib.Path)
    parser.add_argument("--historical-transport", type=pathlib.Path)
    a = parser.parse_args()
    pin, out = a.pinned.resolve(), a.out.resolve()
    if a.action == "plan":
        save(out, base(a.dataset, a.sequence, pin))
    elif a.action == "verify-fpv2":
        require(a.dataset == "fpv2", "wrong candidate executor")
        fpv2(pin, a.sequence, out)
    elif a.action == "audit-fpv2-history":
        require(a.dataset == "fpv2" and a.historical_quality is not None and
                a.historical_transport is not None, "missing FPV2 historical artifacts")
        audit_fpv2_history(pin, a.sequence, out, a.historical_quality, a.historical_transport)
    else:
        require(a.dataset == "mag4d", "wrong candidate executor")
        mag4d(pin, a.sequence, out)


if __name__ == "__main__":
    main()
