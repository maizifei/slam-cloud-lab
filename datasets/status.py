"""Joint offline view of discovery and verified, narrowly scoped qualifications."""
import argparse
import json
from pathlib import Path

from datasets.cli import CATALOG, LEGACY, lookup, read, require, validate

STATUSES = {
    "preparation": {"verified_legacy_bundle", "verified_sensor_only", "verified_candidate_bundle"},
    "native": {"verified_frozen_replay", "verified_compatibility_replay"},
    "geometry": {"verified_geometry_consumer"},
    "candidate": {"verified_gnss_candidate", "verified_candidate_bundle", "qualification_failed"},
}


def index_rows(rows, registry, category):
    require(isinstance(rows, list), "invalid qualification row list")
    indexed = {}
    for row in rows:
        d, s = lookup(registry, row["dataset"], row["sequence"])
        k = (d["id"], s["id"])
        require(k == (row["dataset"], row["sequence"]) and k not in indexed,
                "noncanonical or duplicate qualification row: " + category)
        require(row["status"] in STATUSES[category] and row["runtime_admission"] is False,
                "unsafe qualification status: " + category)
        if category == "native":
            require(s["bundle_route"] == "v2_data_legacy" and row["replay_pass"] is True,
                    "native result not an actual verified legacy replay")
        if category == "candidate":
            require(s["bundle_route"] is None, "candidate incorrectly marked legacy route")
        indexed[k] = row
    return indexed


def overview(registry, legacy, prepared, latest):
    stats = validate(registry, legacy)
    for evidence in (prepared, latest):
        require(evidence["generic_execution"] is False and evidence["promotion"] is False,
                "unsafe qualification evidence policy")
    indexes = {"preparation": index_rows(prepared["cases"], registry, "preparation")}
    for category in ("native", "geometry", "candidate"):
        indexes[category] = index_rows(latest[category], registry, category)
    for k in indexes["native"]:
        require(indexes["preparation"].get(k, {}).get("status") == "verified_legacy_bundle",
                "verified native result missing prepared legacy bundle")
    result, ds_summary = [], []
    for dataset in registry["datasets"]:
        did = dataset["id"]
        group = []
        for seq in dataset["sequences"]:
            sid = seq["id"]
            k = did, sid
            row = {"dataset": did, "sequence": sid, "aliases": seq["aliases"],
                   "provider": dataset["provider"], "source_lock": dataset["source"]["lock"],
                   "discovery_stage": seq["stage"], "discovery_tracks": seq["tracks"],
                   "bundle_route": seq["bundle_route"], "discovery_notes": seq["notes"],
                   "discovery_evidence": seq["evidence"]}
            for category, index in indexes.items():
                row[category] = index.get(k)
            # These are operation labels for existing scoped adapters, not an
            # authorization or a dynamic recipe generation mechanism.
            ops = []
            if row["native"] is not None:
                ops.append("i2nav_compat_replay" if row["native"]["adapter"] == "i2nav_compat"
                           else "frozen_native_replay")
            if row["geometry"] is not None:
                ops.append("geometry_smoke")
            row.update(reviewed_operation_types=ops, runtime_admission=False,
                       formal_accuracy_promotion=False)
            group.append(row)
        result.extend(group)
        ds_summary.append({"dataset": did, "name": dataset["name"],
                           "provider": dataset["provider"], "sequences": len(group),
                           "legacy_bundle_routes": sum(bool(r["bundle_route"]) for r in group),
                           **{c: sum(r[c] is not None for r in group) for c in indexes}})
    return {"schema_version": 1, "catalog_summary": stats,
            "qualification_summary": {
                "legacy_bundle_routes": sum(d["legacy_bundle_routes"] for d in ds_summary),
                **{c: len(index) for c, index in indexes.items()},
                "reviewed_native_operations": len(indexes["native"]),
                "reviewed_geometry_operations": len(indexes["geometry"])},
            "datasets": ds_summary, "rows": result, "blocked_routes": latest.get("blocked", []),
            "qualification_source": "datasets.preparation.verify_all + datasets.preparation_ds8.verify",
            "generic_execution": False, "promotion": False,
            "notes": "Discovery, preparation, actual scoped replays, sampled geometry and candidate "
                     "preparation are separate and may overlap for a sequence. Null means no verified "
                     "receipt indexed in this layer, not necessarily unavailable. No dispatch or "
                     "multi-dataset accuracy aggregation is performed here."}


def select_view(doc, dataset=None, sequence=None, registry=None):
    """Filter exact registered dataset/sequence (or a known alias)."""
    rows = doc["rows"]
    if sequence is not None:
        require(dataset is not None and registry is not None, "sequence requires dataset")
        d, s = lookup(registry, dataset, sequence)
        dataset, sequence = d["id"], s["id"]
    if dataset is not None:
        require(any(d["dataset"] == dataset for d in doc["datasets"]), "unknown dataset")
        rows = [r for r in rows if r["dataset"] == dataset]
    if sequence is not None:
        rows = [r for r in rows if r["sequence"] == sequence]
        require(len(rows) == 1, "unknown canonical sequence")
    return rows


def cell(value):
    return str(value).replace("|", "\\|").replace("\n", " ").replace("\r", " ")


def status(row, key):
    return row[key]["status"] if row[key] is not None else "—"


def markdown(doc, rows=None):
    lines = ["# Dataset qualification overview", "",
             "Read-only, verified archive view. **No generic execution or accuracy promotion.**", ""]
    if rows is None:
        c, q = doc["catalog_summary"], doc["qualification_summary"]
        lines += [f"Discovery: {c['datasets']} datasets, {c['sequences']} sequences, "
                  f"{c['provenance']} provenance records.",
                  f"Scoped receipts: {q['preparation']} preparation, {q['native']} native "
                  f"compatibility/frozen replays, {q['geometry']} sampled geometry consumers, "
                  f"{q['candidate']} candidate outcomes. Overlap is intentional.",
                  "", "| Dataset | Provider | Discovery sequences | Legacy routes | Prepared | "
                  "Actual replays | Geometry | Candidates |",
                  "|---|---|---:|---:|---:|---:|---:|---:|"]
        for d in doc["datasets"]:
            lines.append("| " + " | ".join(cell(d[k]) for k in (
                "dataset", "provider", "sequences", "legacy_bundle_routes", "preparation",
                "native", "geometry", "candidate")) + " |")
    else:
        lines += ["| Dataset / canonical sequence | Discovery stage | Discovery tracks | "
                  "Preparation | Native replay | Geometry | Candidate | Reviewed operation types |",
                  "|---|---|---|---|---|---|---|---|"]
        for r in rows:
            tracks = "; ".join(f"{k}: {v['status']}" for k, v in
                               sorted(r["discovery_tracks"].items())) or "—"
            fields = [r["dataset"] + "/" + r["sequence"], r["discovery_stage"], tracks,
                      *(status(r, k) for k in STATUSES),
                      ", ".join(r["reviewed_operation_types"]) or "—"]
            lines.append("| " + " | ".join(cell(f) for f in fields) + " |")
    lines += ["", doc["notes"],
              "Reviewed operation labels require exact reviewed dispatch requests and "
              "adapter-specific gates; they do not authorize arbitrary execution."]
    return "\n".join(lines) + "\n"


def main():
    from datasets.preparation import verify_all
    from datasets.preparation_ds8 import verify

    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("action", choices=("summary", "list", "inspect"), nargs="?", default="summary")
    p.add_argument("--dataset")
    p.add_argument("--sequence")
    p.add_argument("--format", choices=("json", "markdown"), default="json")
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    require(a.action != "inspect" or (a.dataset is not None and a.sequence is not None),
            "inspect requires dataset and sequence")
    require(a.action != "summary" or (a.dataset is None and a.sequence is None),
            "use list or inspect to filter")
    registry = read(CATALOG)
    doc = overview(registry, read(LEGACY), verify_all(), verify())
    rows = None if a.action == "summary" else select_view(doc, a.dataset, a.sequence, registry)
    if a.format == "markdown":
        rendered = markdown(doc, rows)
    elif a.action == "summary":
        rendered = json.dumps({k: v for k, v in doc.items() if k != "rows"},
                              ensure_ascii=False, indent=2) + "\n"
    else:
        selected = {k: v for k, v in doc.items()
                                      if k not in ("rows", "datasets")}
        selected["rows"] = rows
        rendered = json.dumps(selected, ensure_ascii=False, indent=2) + "\n"
    if a.out is not None:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        with a.out.open("x", encoding="utf-8") as f:
            f.write(rendered)
    print(rendered, end="")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError) as error:
        raise SystemExit(str(error))
