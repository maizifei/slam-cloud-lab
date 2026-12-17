#!/usr/bin/env python3
"""Freeze upstream ROS1 auxiliary dependency branches in the Docker build recipe."""
import json
import re
import sys
from pathlib import Path

manifest = json.loads(Path(sys.argv[1]).read_text())
checkout = Path(sys.argv[2])
vcs = checkout / "catkin_workspace.vcs"
text = vcs.read_text()
for name, sha in manifest["upstream"]["catkin_dependencies"].items():
    text, n = re.subn(r"(?m)(^  " + re.escape(name) + r":\n    type: git\n    url: [^\n]+\n    version: )master$", r"\g<1>" + sha, text)
    if n != 1:
        raise RuntimeError(f"Expected exactly one master dependency for {name}; got {n}")
vcs.write_text(text)
