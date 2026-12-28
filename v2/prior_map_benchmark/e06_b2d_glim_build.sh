#!/usr/bin/env bash
set -eo pipefail
src=/ws/src/glim_localization
git config --global --add safe.directory "$src"
[[ "$(git -C "$src" rev-parse HEAD)" == df7c548796f749e069fc9ece57271f9ab733b4ad ]]
cd /etc/glim_localization/inputs
find . -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > /evidence/image-inputs-actual.txt
diff -u /evidence/image-inputs-expected.txt /evidence/image-inputs-actual.txt
bash "$src/scripts/check_deps.sh" 2>&1 | tee /evidence/dependencies.log
dpkg-query -W -f='${Package}\t${Version}\n' > /evidence/packages.tsv
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
cd /ws/build
colcon --log-base /ws/build/log build --base-paths "$src" --build-base /ws/build/build --install-base /ws/build/install --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_TESTING=OFF -DBUILD_TOOLS=ON -DBUILD_WITH_CUDA=OFF -DGLIM_LOCALIZATION_USE_AMENT=ON 2>&1 | tee /evidence/colcon.log
source /ws/build/install/setup.bash
ros2 pkg executables glim_localization | tee /evidence/core-executables.txt
ros2 pkg executables glim_localization_ros2 | tee /evidence/ros2-executables.txt
root=/ws/build/install/glim_localization
for lib in "$root/lib/libodometry_localization_cpu.so" "$root/lib/glim_localization/map_compiler"; do
  test -f "$lib"
  sha256sum "$lib" >> /evidence/native-binaries.sha256
  ldd "$lib" | tee "/evidence/$(basename "$lib").ldd.txt"
  ! grep -q 'not found' "/evidence/$(basename "$lib").ldd.txt"
done
# Upstream prints usage and exits 1 with fewer than two positional arguments.
rc=0
"$root/lib/glim_localization/map_compiler" --help > /evidence/map-compiler-help.txt 2>&1 || rc=$?
[[ "$rc" == 1 || "$rc" == 0 ]]
grep -q -- '--grid-size' /evidence/map-compiler-help.txt
grep -q 'glim_localization_node' /evidence/ros2-executables.txt
node=/ws/build/install/glim_localization_ros2/lib/glim_localization_ros2/glim_localization_node
[[ -x "$node" ]]
sha256sum "$node" >> /evidence/native-binaries.sha256
ldd "$node" | tee /evidence/glim-localization-node.ldd.txt
! grep -q 'not found' /evidence/glim-localization-node.ldd.txt

# Freeze the actual installed tree for the follow-up replay, mounted at this
# exact same prefix; no build tree or container credentials are archived.
tar -C /ws/build -czf /evidence/S5-install.tgz install
(cd /evidence && sha256sum S5-install.tgz > S5-install.sha256)
