"""Select only the predeclared, previously unplayed Campus06 from C1 evidence."""
import json
import os
from pathlib import Path

I = Path("inventory")
E = Path("evidence/run13c6")
E.mkdir(parents=True, exist_ok=True)
sequence = os.environ["MSN_SEQUENCE"]
assert sequence == "06_1128_outdoor_campus"
original = json.loads((I / "selection.json").read_text())
assert sequence not in {x["sequence"] for x in original}, "not a held-out sequence"
choices = [x for x in json.loads((I / "sequence_audit.json").read_text()) if x["sequence"] == sequence]
assert len(choices) == 1 and choices[0]["eligible"], "C1 audit does not support selected sequence"
choice = choices[0]
assert choice["bag_bytes"] < 15*1024**3 and choice["rtk_file"].endswith(".pos"), choice
members = json.loads((I / "archive_members.json").read_text())
bag = next(x for x in members if x["name"] == choice["bag"])
assert bag["bytes"] == choice["bag_bytes"]
(E / "c1_original_selection.json").write_text(json.dumps(original, indent=2))
(E / "heldout_selection.json").write_text(json.dumps([choice], indent=2))
# Isolated local staging selection. The source manifest and C1 artifact remain untouched.
(I / "selection.json").write_text(json.dumps([choice], indent=2))
print(json.dumps(choice, indent=2))
