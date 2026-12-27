#!/usr/bin/env bash
# One job: run one scenario in the simulation container, print a summary, and exit with the test's code.
#
#   ./run_job.sh [--seed N] [--scenario FILE] [--film]
#
# --seed: the world to generate (default: a random one). --scenario: a JSON file that fixes some or
# all of what the seed would decide. --film: also record two videos of the run, from above the
# warehouse and from behind the robot; it makes the run several times slower.
#
# SIM_IMAGE, CPUSET  the image, and the CPUs the container may use (empty: no limit).
# JOB_TMP            where the job keeps its lock and the container's shared memory while it runs
#                    (default /dev/shm).
#
# Exit: 0 passed, 1 failed, 2 the harness had a problem (nothing was judged), 128 + the signal when the
# job was interrupted.
set -euo pipefail

usage() { sed -n '2,15p' "$0" >&2; exit 2; }
fail() { echo "$*" >&2; exit 2; }  # a problem of the harness must never look like a failed test

SIM_IMAGE=${SIM_IMAGE:-summit-xl-e2e-sim:local}
CPUSET=${CPUSET-0-3}  # a GitHub hosted runner has 4 CPUs
JOB_TMP=${JOB_TMP:-/dev/shm}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}

seed=$RANDOM scenario= film=
while [ $# -gt 0 ]; do
  if [ "$1" = --film ]; then
    film=1
    shift
    continue
  fi
  [ $# -ge 2 ] || usage
  case $1 in
    --seed) seed=$2 ;;
    --scenario) scenario=$2 ;;
    *) usage ;;
  esac
  shift 2
done
[ -z "$scenario" ] || [ -f "$scenario" ] || fail "No such scenario file: $scenario"
[ -d "$JOB_TMP" ] || fail "JOB_TMP is not a folder: $JOB_TMP"

# One job at a time: the container has a fixed name, and two runs on the host's network would hear
# each other.
exec 9> "$JOB_TMP/e2e-job.lock"
flock -n 9 || fail "Another job is running. Not starting."
[ -z "$(docker ps -aq -f 'name=^e2e-sim$')" ] ||
  fail "A container named e2e-sim exists: an earlier job left it. Remove it first. Not starting."

here=$(cd "$(dirname "$0")" && pwd)
label=seed$seed
[ -z "$scenario" ] || label=$(basename "$scenario" .json)
out=$here/out/$(date -u +%Y%m%dT%H%M%SZ)-$label
mkdir -p "$out"
[ -z "$scenario" ] || cp "$scenario" "$out/overrides.json"

# The job's own folder, in memory, is the container's /dev/shm, so that the ROS 2 nodes leave nothing
# in the host's.
tmp=$(mktemp -d -p "$JOB_TMP" e2e-job.XXXXXX)
trap 'rmdir "$tmp" 2>/dev/null || echo "Left behind, not empty: $tmp" >&2' EXIT

job() {
  local rc=0
  set +e        # every step of the clean-up runs, whatever the one before it did
  trap '' PIPE  # and a log pipe that has gone away does not end it either

  stop_all() {  # also on Ctrl-C and on errors: nothing may be left running
    trap - EXIT
    docker stop -t 10 e2e-sim >/dev/null 2>&1
    # What the container wrote belongs to root. Give the run's files to the caller and empty the job's folder.
    docker run --rm -v "$out:/out" -v "$tmp:/job" --entrypoint sh "$SIM_IMAGE" -c \
      'chown -R "$0" /out; find /job -mindepth 1 -delete' "$(id -u):$(id -g)"
  }
  trap stop_all EXIT

  docker run --rm --init --name e2e-sim --network host -v "$tmp:/dev/shm" ${CPUSET:+--cpuset-cpus "$CPUSET"} \
    -e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    -v "$here/e2e:/e2e:ro" -v "$out:/out" "$SIM_IMAGE" \
    python3 /e2e/run_scenario.py --seed "$seed" --out /out ${scenario:+--overrides /out/overrides.json} \
    ${film:+--film} || rc=$?
  case $rc in
    0 | 1 | 2 | 130) ;;
    *) echo "The simulation container ended with code $rc: that is not a verdict."; rc=2 ;;
  esac

  stop_all
  python3 - "$out" <<'EOF'
import json, pathlib, sys
out = pathlib.Path(sys.argv[1])
try:
    r = json.loads((out / "result.json").read_text())
except (OSError, ValueError):
    sys.exit(f"No result in {out}: the test did not finish.")
try:
    sc = json.loads((out / "scenario.json").read_text())
except (OSError, ValueError):
    sys.exit(f'No world was generated: {r["status"]} {r["reason"]}. See {out}/job.log.')
pose = lambda p: f'({p["x"]:.1f}, {p["y"]:.1f})'
print(f"""
== run ====================================================
seed      {sc["seed"]}
route     {pose(sc["start"])} to {pose(sc["goal"])}, {sc["path_length_m"]} m, {len(sc["props"])} props ({sc["route_props"]} on the route)
verdict   {r["status"]} {r["reason"]}
from      {r["start_utc"]}
to        {r["end_utc"]}
sim time  {r.get("sim_time_s")} s at {r.get("rtf")} of real time
files     {out}""")
EOF
  exit "$rc"
}

rc=0
trap : INT TERM HUP  # this shell outlives an interrupted job, so that its clean-up comes after the job's
job 2>&1 | (trap '' INT TERM HUP; exec tee "$out/job.log") || rc=${PIPESTATUS[0]}
exit "$rc"
