"""The runs of one CI workflow, as JSON for its job matrix: python3 e2e/ci_runs.py RUN_ID [SEED ...]"""
import json
import random
import sys


def runs(run_id, seeds=()):
    """Three seeds drawn from the run id (so a re-run repeats them), or the given ones, then the world the robot fails in."""
    seeds = [int(s) for s in seeds] or random.Random(int(run_id)).sample(range(100000), 3)
    return [{"name": f"seed-{s}", "args": f"--seed {s} --scenario e2e/scenarios/local_props.json", "red": False}
            for s in seeds] + [{"name": "pinned-red", "args": "--scenario e2e/scenarios/pinned_red.json", "red": True}]


if __name__ == "__main__":
    print(json.dumps(runs(sys.argv[1], sys.argv[2:])))
