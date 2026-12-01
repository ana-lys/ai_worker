#!/usr/bin/env bash
# MuJoCo upgrade check for ffw_collision_checker.
#
# Builds a private copy of this package against each requested MuJoCo
# release (never touches 3rd_party/mujoco or the workspace install), then
# runs the same checks on every version, the current pin included:
#   1. build      - all C++ targets compile and link (API compatibility)
#   2. load       - every robotis_ffw scene loads, steps 500x, no NaN
#   3. unit       - ffw_ik_solver_test --unit-tests on the SMTM IK scene
#   4. replay     - recorded teleop session through ffw_ik_replay
#   5. benchmark  - seeded IK benchmark with the live teleop fold settings
#                   (same motions for every version)
# compare.py then diffs every version against the pinned baseline.
#
# Usage:  test/mujoco_upgrade/run.sh [-n NUM_MOTIONS] [-w WORKDIR] VERSION...
#   e.g.  test/mujoco_upgrade/run.sh 3.17.0 4.0.1
# Offline / CPU only; safe to run while the robot is up (no ROS traffic).
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$(cd "${HERE}/../.." && pwd)"
NUM=300
WORK="${TMPDIR:-/tmp}/ffw_mujoco_upgrade"
while getopts "n:w:" o; do
  case $o in n) NUM=$OPTARG ;; w) WORK=$OPTARG ;; *) exit 2 ;; esac
done
shift $((OPTIND - 1))
BASE="$(sed -n 's/^LATEST_VER="\(.*\)"/\1/p' "${PKG}/3rd_party/install_mujoco.sh")"
VERSIONS=("${BASE}" "$@")
mkdir -p "${WORK}"
echo "[mjup] package  ${PKG}"
echo "[mjup] workdir  ${WORK}"
echo "[mjup] baseline ${BASE}; candidates: $*"

set +u
source /opt/ros/"${ROS_DISTRO:-jazzy}"/setup.bash
[ -f "${PKG}/../../../install/setup.bash" ] && source "${PKG}/../../../install/setup.bash"
set -u

SCENE=scene_inverse_kinematic_smtm.xml
for V in "${VERSIONS[@]}"; do
  W="${WORK}/${V}"
  SRC="${W}/src/ffw_collision_checker"
  echo; echo "================ MuJoCo ${V} ================"
  mkdir -p "${W}/src"
  # 1. stage a copy (proxsuite shared via symlink: same pinned build)
  rsync -a --delete \
    --exclude scripts/.venv --exclude 3rd_party/mujoco --exclude 3rd_party/proxsuite \
    --exclude test/mujoco_upgrade --exclude '*.csv' --exclude MUJOCO_LOG.TXT \
    "${PKG}/" "${SRC}/"
  ln -sfn "${PKG}/3rd_party/proxsuite" "${SRC}/3rd_party/proxsuite"
  sed -i "s/^TAG_NAME=.*/TAG_NAME=\"${V}\"/; s/^LATEST_VER=.*/LATEST_VER=\"${V}\"/" \
    "${SRC}/3rd_party/install_mujoco.sh"

  # 2. build
  B0=$(date +%s)
  if ! (cd "${W}" && colcon --log-base "${W}/log" build --base-paths "${W}/src" \
        --build-base "${W}/build" --install-base "${W}/install" \
        --packages-select ffw_collision_checker \
        --cmake-args -DCMAKE_BUILD_TYPE=Release > "${W}/build.log" 2>&1); then
    echo "build=FAIL" > "${W}/status"
    echo "[mjup] ${V}: BUILD FAILED - errors:"
    grep -E "error:|Error" "${W}/build.log" "${W}"/log/latest_build/ffw_collision_checker/stdout_stderr.log 2>/dev/null | head -20
    continue
  fi
  echo "build=OK" > "${W}/status"
  echo "build_s=$(( $(date +%s) - B0 ))" >> "${W}/status"
  echo "deprecated_warnings=$(grep -c 'deprecated' "${W}/log/latest_build/ffw_collision_checker/stdout_stderr.log" || true)" >> "${W}/status"
  echo "[mjup] ${V}: build OK ($(grep build_s "${W}/status" | cut -d= -f2) s)"

  MJ="${SRC}/3rd_party/mujoco"
  export LD_LIBRARY_PATH="${MJ}/lib:${LD_LIBRARY_PATH:-}"
  set +u; source "${W}/install/setup.bash"; set -u
  BIN="${W}/install/ffw_collision_checker/lib/ffw_collision_checker"
  SHARE="$(ros2 pkg prefix ffw_collision_checker)/share/ffw_collision_checker"
  [ "${SHARE#${W}}" != "${SHARE}" ] || { echo "[mjup] wrong overlay: ${SHARE}"; exit 1; }
  # Every binary must resolve libmujoco to THIS version's copy.
  LINKED=$(ldd "${BIN}/ffw_ik_replay" | awk '/libmujoco/{print $3}')
  echo "linked_lib=${LINKED}" >> "${W}/status"

  # 3. scene load / step
  g++ -O2 -std=c++17 "${HERE}/load_check.cpp" -I"${MJ}/include" -L"${MJ}/lib" -lmujoco \
      -Wl,-rpath,"${MJ}/lib" -o "${W}/load_check"
  (cd "${SHARE}/3rd_party/robotis_ffw" && "${W}/load_check" $(ls scene*.xml ffw_*.xml)) \
      > "${W}/load.csv" 2> "${W}/load.err" || true
  echo "[mjup] ${V}: scenes loaded $(awk -F, 'NR>1&&$3==1' "${W}/load.csv" | wc -l)/$(($(wc -l < "${W}/load.csv") - 1))"

  # 4. unit tests
  set +e
  (cd "${W}" && timeout 600 "${BIN}/ffw_ik_solver_test" --unit-tests --scene=${SCENE}) > "${W}/unit.log" 2>&1
  echo "unit_rc=$?" >> "${W}/status"

  # 5. replay of the recorded teleop session
  zcat "${HERE}/fixtures/ticks.csv.gz" > "${W}/ticks.csv"
  T0=$(date +%s.%N)
  (cd "${W}" && "${BIN}/ffw_ik_replay" --scene=${SCENE} --start="${HERE}/fixtures/start_q.txt" \
      --ticks="${W}/ticks.csv" --out="${W}/replay.csv") > "${W}/replay.log" 2>&1
  echo "replay_rc=$? replay_s=$(echo "$(date +%s.%N) - ${T0}" | bc)" | tr ' ' '\n' >> "${W}/status"

  # 6. seeded benchmark
  (cd "${W}" && timeout 3600 "${BIN}/ffw_ik_solver_test" --benchmark --num-tests=${NUM} --seed=1 --fold=teleop \
      --scene=${SCENE} --out="${W}/bench.csv") > "${W}/bench.log" 2>&1
  echo "bench_rc=$?" >> "${W}/status"
  set -e
  echo "[mjup] ${V}: $(tr '\n' ' ' < "${W}/status")"
done

echo
python3 "${HERE}/compare.py" "${WORK}" "${VERSIONS[@]}"
