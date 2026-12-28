#!/usr/bin/env bash
# One job: start the INSAION agent, run one scenario in the simulation container, stop the agent
# (that is when it uploads the recording), print a summary, and exit with the test's code.
#
#   ./run_job.sh [--seed N] [--scenario FILE] [--film]
#
# --seed: the world to generate (default: a random one). --scenario: a JSON file that fixes some or
# all of what the seed would decide. --film: also record two videos of the run, from above the
# warehouse and from behind the robot; it makes the run several times slower.
#
# INSAION_CREDS_DIR                    a folder with the device's device_id.txt and device_token.txt, or
# INSAION_PASS_ID, INSAION_PASS_TOKEN  the names of two `pass` entries that hold the two values.
#                                      With neither, the test runs with no agent.
# SIM_IMAGE, AGENT_IMAGE, CPUSET       images, and the CPUs both containers share (empty: no limit).
# JOB_TMP                              where the job keeps its lock, the credentials and the containers'
#                                      shared memory while it runs. Keep it in memory (default /dev/shm).
#
# Exit: 0 passed, 1 failed, 2 the harness had a problem (nothing was judged), 4 the device token
# got into the log, 128 + the signal when the job was interrupted. Only a run that passed is not uploaded.
set -euo pipefail  # never -x: the credentials pass through this script

usage() { sed -n '2,19p' "$0" >&2; exit 2; }
fail() { echo "$*" >&2; exit 2; }  # a problem of the harness must never look like a failed test

SIM_IMAGE=${SIM_IMAGE:-summit-xl-e2e-sim:local}
AGENT_IMAGE=${AGENT_IMAGE:-ghcr.io/insaion/agent:v1.5.1-lyrical}
CPUSET=${CPUSET-0-3}  # a GitHub hosted runner has 4 CPUs
JOB_TMP=${JOB_TMP:-/dev/shm}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-77}
# The agent's image holds three ROS middlewares and the simulation's one: both are told to use that one
ros_env=(-e ROS_DOMAIN_ID -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp)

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
agent=
case ${INSAION_CREDS_DIR:+d}${INSAION_PASS_ID:+i}${INSAION_PASS_TOKEN:+t} in
  d | it) agent=1 ;;
  "") ;;
  *) fail "Set INSAION_CREDS_DIR, or both INSAION_PASS_ID and INSAION_PASS_TOKEN, or none of the three." ;;
esac

# One job at a time: the containers have fixed names, and one INSAION device records one job.
exec 9> "$JOB_TMP/e2e-job.lock"
flock -n 9 || fail "Another job is running. Not starting."
for name in e2e-sim insaion-agent; do
  [ -z "$(docker ps -aq -f "name=^${name}\$")" ] ||
    fail "A container named $name exists: an earlier job left it. Remove it first. Not starting."
done

here=$(cd "$(dirname "$0")" && pwd)
label=seed$seed
[ -z "$scenario" ] || label=$(basename "$scenario" .json)
out=$here/out/$(date -u +%Y%m%dT%H%M%SZ)-$label
mkdir -p "$out"
[ -z "$scenario" ] || cp "$scenario" "$out/overrides.json"

# The job's own folder, in memory. It holds the shared memory of the two containers, so that nothing
# is left in the host's /dev/shm, and the agent's state folder. The device credentials are copied into
# that state folder and nowhere else; from `pass` they never reach a disk.
tmp=$(mktemp -d -p "$JOB_TMP" e2e-job.XXXXXX)
state=$tmp/state
mkdir "$tmp/shm" "$state"
trap 'rm -f "$state/device_id.txt" "$state/device_token.txt"
      rmdir "$state" "$tmp/shm" "$tmp" 2>/dev/null || echo "Left behind, not empty: $tmp" >&2' EXIT
shared=(--network host -v "$tmp/shm:/dev/shm" ${CPUSET:+--cpuset-cpus "$CPUSET"})
if [ -n "${INSAION_CREDS_DIR:-}" ]; then
  (umask 077 && cp "$INSAION_CREDS_DIR/device_id.txt" "$INSAION_CREDS_DIR/device_token.txt" "$state/") ||
    fail "INSAION_CREDS_DIR must hold device_id.txt and device_token.txt, and you must be able to read them."
elif [ -n "$agent" ]; then
  (umask 077
   pass show "$INSAION_PASS_ID" | sed -n 1p | tr -d '\n' > "$state/device_id.txt" &&
     pass show "$INSAION_PASS_TOKEN" | sed -n 1p | tr -d '\n' > "$state/device_token.txt") ||
    fail "pass could not read one of the two entries."
fi
[ -z "$agent" ] || { [ -s "$state/device_id.txt" ] && [ -s "$state/device_token.txt" ]; } ||
  fail "One of the two device credentials is empty."

job() {
  local rc=0 passed="" upload="no agent"
  set +e        # every step of the clean-up runs, whatever the one before it did
  trap '' PIPE  # and a log pipe that has gone away does not end it either

  stop_all() {  # also on Ctrl-C and on errors: nothing may be left running, the next job needs the device
    trap - EXIT
    docker stop -t 10 e2e-sim >/dev/null 2>&1
    if [ -n "$passed" ] && [ -n "$agent" ]; then
      # The device uploads whenever a recording ends, so this one must not end: a kill leaves the agent no time to
      docker kill insaion-agent >/dev/null
      docker rm -f insaion-agent >/dev/null
      upload="none: the test passed"
    elif [ -n "$(docker ps -aq -f 'name=^insaion-agent$')" ]; then
      echo "Stopping the agent: it ends the recording and uploads it (up to 6 minutes)."
      docker stop -t 360 insaion-agent >/dev/null
      local lines agent_rc
      lines=$(docker logs insaion-agent 2>&1 | grep -e ExitUpload -e 'is not uploaded')
      echo "${lines:-No [ExitUpload] lines: automatic upload on stop is off for this device, or the agent did not run.}"
      agent_rc=$(docker inspect -f '{{.State.ExitCode}}' insaion-agent)
      docker rm insaion-agent >/dev/null
      case $agent_rc:$lines in
        0:*"Recording uploaded"*) upload="uploaded" ;;
        *) upload="NOT uploaded (agent exit $agent_rc)" ;;
      esac
    fi
    # What the containers wrote belongs to root. Give it to the caller and empty the job's folder,
    # except for the credentials: the check of the log at the end still needs the token.
    docker run --rm -v "$out:/out" -v "$tmp:/job" --entrypoint sh "$SIM_IMAGE" -c \
      'chown -R "$0" /out /job; find /job/shm /job/state -mindepth 1 ! -name "device_*.txt" -delete' \
      "$(id -u):$(id -g)"
  }
  trap stop_all EXIT

  if [ -n "$agent" ]; then
    docker run -d --name insaion-agent "${shared[@]}" --pid host \
      -v /proc:/host/proc:ro -v /sys:/host/sys:ro -v /etc:/host/etc:ro \
      -v "$state:/var/lib/insaion-agent" \
      -e INSAION_PROCSTAT_PATTERN='gz|ros2|python3' "${ros_env[@]}" \
      "$AGENT_IMAGE" >/dev/null || { echo "The agent container could not be started."; exit 2; }
    sleep 15  # the agent has no ready signal; it must be on the ROS graph before the test starts
    if [ -z "$(docker ps -q -f 'name=^insaion-agent$')" ]; then
      echo "The agent stopped right after starting. Its last lines:"
      docker logs insaion-agent 2>&1 | tail -n 20 | grep -vF -f "$state/device_token.txt"
      exit 2
    fi
  else
    echo "No device credentials are set: running without the agent, nothing is recorded."
  fi

  docker run --rm --init --name e2e-sim "${shared[@]}" "${ros_env[@]}" \
    -v "$here/e2e:/e2e:ro" -v "$out:/out" "$SIM_IMAGE" \
    python3 /e2e/run_scenario.py --seed "$seed" --out /out ${scenario:+--overrides /out/overrides.json} \
    ${film:+--film} || rc=$?
  case $rc in
    0 | 1 | 2 | 130) ;;
    *) echo "The simulation container ended with code $rc: that is not a verdict."; rc=2 ;;
  esac

  [ "$rc" != 0 ] || passed=1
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
  echo "upload    $upload"
  if [ -n "$agent" ] && [ -z "$passed" ] && [ "$upload" != uploaded ]; then
    echo "The recording was not uploaded."
  fi
  exit "$rc"
}

rc=0
trap : INT TERM HUP  # this shell outlives an interrupted job: the check and the clean-up below still run
job 2>&1 | (trap '' INT TERM HUP; exec tee "$out/job.log") || rc=${PIPESTATUS[0]}
if [ -n "${INSAION_CREDS_DIR:-}" ] && ! cmp -s "$state/device_token.txt" "$INSAION_CREDS_DIR/device_token.txt"; then
  # The job's copy dies with the job, and INSAION refuses the old token from now on
  if cp "$state/device_id.txt" "$state/device_token.txt" "$INSAION_CREDS_DIR/"; then
    echo "The agent changed the device token during this run. $INSAION_CREDS_DIR holds the new one:" \
      "renew every other copy, such as a CI secret." >&2
  else
    echo "The agent changed the device token and it could not be saved: register the device again." >&2
    rc=2
  fi
fi
if [ -n "$agent" ]; then
  found=0
  grep -qF -f "$state/device_token.txt" "$out/job.log" || found=$?
  case $found in
    0) rm -f "$out/job.log"  # on GitHub the run's folder becomes an artifact that others can download
       echo "The device token got into the job's output: $out/job.log is deleted. Replace the device in INSAION." >&2
       rc=4 ;;
    1) ;;
    *) echo "$out/job.log could not be checked for the device token." >&2; rc=2 ;;
  esac
fi
exit "$rc"
