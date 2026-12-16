"""Strict repeat gate, independent of metric ranking."""
import csv,json,sys
from pathlib import Path
d=Path(sys.argv[1])
assert (d/"status.txt").read_text().strip()=="pass"
m=json.loads((d/"run10_metrics.json").read_text())
assert m["all"]["n"]==36 and m["adapter"]["heading_locked"]
assert all(x["association_rejected"]==0 and x["buffer_rejected"]==0 for x in m["factors"].values())
if sys.argv[2] in ("R2","R3"):
    sys.exit(0)
p=list(csv.DictReader((d/"c1_gnss_pairs.csv").open()))
f=list(csv.DictReader((d/"factor_events.csv").open()))
assert {float(x["timestamp"]) for x in p if int(x["submitted"])}=={float(x["measurement_timestamp"]) for x in f if x["measurement"]=="GNSS_fixed" and x["status"]=="buffered"}
