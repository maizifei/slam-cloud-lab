#!/usr/bin/env bash
set -euo pipefail
mkdir -p evidence
check() { "$1" -c 'import numpy as n, scipy as s, yaml as y, sys; print(sys.executable,n.__version__,s.__version__,y.__version__); assert n.__version__=="1.26.4" and s.__version__=="1.11.4"'; }
if check /usr/bin/python3; then
  echo /usr/bin >> "$GITHUB_PATH"
elif timeout -k 10s 45s python3 -m venv "$RUNNER_TEMP/map4p-venv" && \
     timeout -k 10s 180s "$RUNNER_TEMP/map4p-venv/bin/pip" --disable-pip-version-check --retries 2 --timeout 25 install --only-binary=:all: 'numpy==1.26.4' 'scipy==1.11.4' 'PyYAML==6.0.1' && \
     check "$RUNNER_TEMP/map4p-venv/bin/python3"; then
  echo "$RUNNER_TEMP/map4p-venv/bin" >> "$GITHUB_PATH"
else
  # Unlike Map-4O, no unconstrained apt network wait.
  for i in 1 2; do
    if sudo timeout -k 10s 150s apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=20 -o Acquire::https::Timeout=20 update && \
       sudo timeout -k 10s 180s apt-get -o Acquire::Retries=1 -o Acquire::http::Timeout=20 -o Acquire::https::Timeout=20 -y --no-install-recommends install python3-numpy python3-scipy python3-yaml && check /usr/bin/python3; then
      echo /usr/bin >> "$GITHUB_PATH"; exit 0
    fi
  done
  echo "Bounded numerical dependency installation failed" >&2; exit 1
fi
