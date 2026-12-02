#!/usr/bin/env bash
# One benchmark session (design.md, "Benchmark"; PLAN.md, P10): every OCP,
# the bare-crocoddyl baseline, the rolling buffer against updating every node
# (T10.2), then a perf profile per OCP (T10.1). Run on an otherwise idle
# machine, on AC power; it asks for sudo (CPU governor, real-time priority,
# perf) and puts the governor back at the end.
#
#   BUILD=<build dir> agimus_controller_cpp/benchmark/run_session.sh
#
# BUILD: a Release build with AGIMUS_CONTROLLER_BUILD_BENCHMARKS=ON and
# AGIMUS_CONTROLLER_RT_CHECKS=OFF (benchmark/CMakeLists.txt). CPU: the core
# to pin to; leave its SMT sibling idle. Results go to OUT.
set -euo pipefail

BUILD=${BUILD:?set BUILD to the benchmark build directory}
BENCH="$BUILD/bin/bench_mpc" # jrl_configure_defaults: executables in bin/
OUT=${OUT:-bench_$(date +%Y%m%d_%H%M)}
CPU=${CPU:-3}
TICKS=${TICKS:-1000}
PROFILE_TICKS=${PROFILE_TICKS:-3000}
PERF=${PERF:-perf}
OCPS=(goal_reaching goal_reaching_toml collision visual_servoing force_feedback)

mkdir -p "$OUT"
governors=(/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor)
previous=$(cat "${governors[0]}")
restore() {
  for g in "${governors[@]}"; do echo "$previous" | sudo tee "$g" >/dev/null; done
}
trap restore EXIT
for g in "${governors[@]}"; do echo performance | sudo tee "$g" >/dev/null; done

export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1
# Highest priority on one core; -E keeps the OpenMP variables.
run() { sudo -E chrt -f 99 taskset -c "$CPU" "$BENCH" --ticks "$TICKS" "$@"; }

{
  run --ocp goal_reaching # the first run prints the conditions and header
  for ocp in "${OCPS[@]:1}"; do run --ocp "$ocp" | tail -n 1; done
  run --mode croco | tail -n 1
  for ocp in goal_reaching_toml collision force_feedback; do
    run --ocp "$ocp" --rolling 1 | tail -n 1
  done
} | tee "$OUT/table.md"

# T10.1: where a tick goes, by library and function (self time).
for ocp in "${OCPS[@]}"; do
  sudo -E "$PERF" record -F 999 -g --call-graph dwarf -o "$OUT/$ocp.perf.data" -- \
    chrt -f 99 taskset -c "$CPU" "$BENCH" --ticks "$PROFILE_TICKS" --ocp "$ocp" \
    >/dev/null
  sudo "$PERF" report -i "$OUT/$ocp.perf.data" --no-children --sort dso,symbol \
    --percent-limit 0.5 --stdio 2>/dev/null >"$OUT/$ocp.profile.txt"
done
sudo chown -R "$(id -u):$(id -g)" "$OUT"
echo "Results in $OUT"
