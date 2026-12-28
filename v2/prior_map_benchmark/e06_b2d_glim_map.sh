#!/usr/bin/env bash
set -eo pipefail
source /ws/build/install/setup.bash
compiler=/ws/build/install/glim_localization/lib/glim_localization/map_compiler
mkdir -p /evidence/native
"$compiler" /input/map.pcd /evidence/native --grid-size 100 --voxel-size 0 --k-neighbors 10 --num-threads 2 2>&1 | tee /evidence/compile.log
