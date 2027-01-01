"""Structural discovery-only registration dry run; never writes registry files."""
import argparse
from copy import deepcopy
import json
import math
import re
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit

from datasets.cli import CATALOG, LEGACY, KEY, read, require, validate

DATASET = {"id", "name", "provider", "source", "evidence", "notes", "sequences"}
SOURCE = {"url", "secret_names", "lock"}
SEQUENCE = {"id", "aliases", "stage", "evidence", "tracks", "bundle_route", "notes"}
PROVENANCE = {"branch", "commit", "path", "blob_sha", "review"}


def nonempty(s):
    return isinstance(s, str) and bool(s.strip())


def valid_path(s):
    if not nonempty(s):
        return False
    path = PurePosixPath(s)
    return not path.is_absolute() and ".." not in path.parts and str(path) == s


def refs(ids, declared, used):
    require(isinstance(ids, list) and ids and all(isinstance(i, str) for i in ids)
            and len(set(ids)) == len(ids) and set(ids) <= declared, "invalid draft provenance reference")
    used.update(ids)


def validate_draft(draft, registry, legacy):
    validate(registry, legacy)
    require(isinstance(draft, dict) and set(draft) == {"schema_version", "draft_only",
            "dataset", "provenance"} and type(draft["schema_version"]) is int and
            draft["schema_version"] == 1 and draft["draft_only"] is True,
            "invalid discovery draft schema")
    d, provenance = draft["dataset"], draft["provenance"]
    require(isinstance(d, dict) and set(d) == DATASET and nonempty(d["id"]) and
            KEY.fullmatch(d["id"]) and nonempty(d["name"]) and nonempty(d["notes"]),
            "invalid draft dataset")
    require(not any(old["id"] == d["id"] for old in registry["datasets"]),
            "dataset id already registered: use a separately reviewed registry update")
    require(isinstance(provenance, dict) and provenance and
            not set(provenance) & set(registry["provenance"]), "provenance ID collision")
    for ref, item in provenance.items():
        require(KEY.fullmatch(ref) and isinstance(item, dict) and set(item) == PROVENANCE and
                nonempty(item["branch"]) and valid_path(item["path"]), "invalid draft provenance fields")
    declared = set(provenance)
    used = set()
    refs(d["evidence"], declared, used)
    source = d["source"]
    require(isinstance(source, dict) and SOURCE <= set(source) <= SOURCE | {"provider", "folder_id"}
            and nonempty(source["url"]) and nonempty(source["lock"]), "invalid draft source schema")
    u = urlsplit(source["url"])
    require(u.scheme == "https" and u.netloc and u.username is None and u.password is None,
            "source must be HTTPS, without embedded credentials")
    require(isinstance(source["secret_names"], list) and
            all(isinstance(n, str) and re.fullmatch(r"[A-Z][A-Z0-9_]*", n)
                for n in source["secret_names"]) and
            len(set(source["secret_names"])) == len(source["secret_names"]),
            "secret names only, no values")
    require("provider" not in source or source["provider"] == d["provider"],
            "source provider differs from dataset provider")
    require("folder_id" not in source or nonempty(source["folder_id"]), "invalid source folder ID")
    refs([source["lock"]], declared, used)
    sequences = d["sequences"]
    require(isinstance(sequences, list) and bool(sequences), "draft needs at least one sequence")
    for s in sequences:
        require(isinstance(s, dict) and SEQUENCE <= set(s) <= SEQUENCE | {"duration_s", "source_file"}
                and nonempty(s["id"]) and isinstance(s["aliases"], list) and
                all(nonempty(a) for a in s["aliases"]) and nonempty(s["notes"]),
                "invalid draft sequence schema")
        require(s["stage"] in {"discovered", "inventoried"} and s["tracks"] == {} and
                s["bundle_route"] is None,
                "discovery draft cannot claim replay, prepared bundle route or tracks")
        refs(s["evidence"], declared, used)
        if "duration_s" in s:
            x = s["duration_s"]
            require(type(x) in {int, float} and math.isfinite(x) and x > 0, "invalid duration")
        if "source_file" in s:
            f = s["source_file"]
            require(isinstance(f, dict) and set(f) == {"path", "bytes", "sha256", "md5", "hash_scope"}
                    and valid_path(f["path"]) and type(f["bytes"]) is int and f["bytes"] > 0
                    and re.fullmatch(r"[0-9a-f]{64}", f["sha256"])
                    and re.fullmatch(r"[0-9a-f]{32}", f["md5"])
                    and f["hash_scope"] in {"provider_metadata", "downloaded_payload"},
                    "invalid optional source-file lock")
    require(used == declared, "unreferenced draft provenance record")
    # In-memory append only. Never create/update canonical registry, catalog
    # markdown, adapter, source lock or dispatch requests from a draft.
    merged = deepcopy(registry)
    merged["datasets"].append(deepcopy(d))
    merged["provenance"].update(deepcopy(provenance))
    stats = validate(merged, legacy)
    return {"schema_version": 1, "dataset": d["id"], "new_sequences": len(sequences),
            "new_provenance_records": len(provenance), "hypothetical_catalog_summary": stats,
            "structural_validation_pass": True, "registry_modified": False,
            "provenance_content_verified": False, "payload_verified": False,
            "runtime_admission": False, "generic_execution": False, "promotion": False,
            "notes": "Dry run only; source, claimed provenance hashes/content, physical contract, "
                     "normalization, consumer scope and reviewed admission need independent real evidence."}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--draft", type=Path, required=True)
    p.add_argument("--out", type=Path)
    a = p.parse_args()
    doc = validate_draft(read(a.draft), read(CATALOG), read(LEGACY))
    payload = json.dumps(doc, indent=2, ensure_ascii=False) + "\n"
    if a.out is not None:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        with a.out.open("x", encoding="utf-8") as f:
            f.write(payload)
    print(payload, end="")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, TypeError, OSError) as error:
        raise SystemExit(str(error))
