"""Fail closed if a restored runtime differs from the B1 binary/dependency receipt."""
import json,sys
from pathlib import Path

a,b=[json.loads(Path(p).read_text()) for p in sys.argv[1:]]
differences={}
for section in ("executables","linked_objects"):
    x,y=a[section],b[section]
    for name in sorted(set(x)|set(y)):
        if x.get(name)!=y.get(name):
            differences[f"{section}/{name}"]={"actual":x.get(name),"expected":y.get(name)}
if differences:
    print(json.dumps(differences,indent=2))
    raise SystemExit("Runtime identity gate failed")
print(f"Exact executable identity and {len(a['linked_objects'])} linked-object receipts: PASS")
