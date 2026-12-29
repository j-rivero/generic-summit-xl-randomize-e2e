"""Host-side checks: no ROS, no Gazebo. Run: python3 -m unittest discover -s e2e -p 'test_*.py'"""
import fcntl
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import uuid
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).parent))
from ci_runs import runs  # noqa: E402
from run_scenario import EXIT, FILM, other_model, record, run_params, verdict  # noqa: E402
import worldgen  # noqa: E402
from worldgen import OVERRIDES, PROPS, WorldgenError, film, generate, load_map  # noqa: E402

RES, N = 0.05, 400  # a 20 m x 20 m map whose origin is (-10, -10)
W = M = M_GREY = None


def write_map(path, grey=False):
    """All free, an occupied border, and a wall along x = 3 from the bottom up to y = 5."""
    rows = []
    for r in range(N):  # r = 0 is the lowest y
        y = -10 + (r + 0.5) * RES
        row = bytearray()
        for c in range(N):
            x = -10 + (c + 0.5) * RES
            v = 254
            if r < 2 or c < 2 or r >= N - 2 or c >= N - 2:
                v = 0
            elif 2.9 <= x <= 3.1 and y <= 5:
                v = 0
            elif grey and 6 <= x <= 8 and 6 <= y <= 8:
                v = 205
            row.append(v)
        rows.append(bytes(row))
    pgm = path.with_suffix(".pgm")
    pgm.write_bytes(b"P5\n%d %d\n255\n" % (N, N) + b"".join(reversed(rows)))  # a PGM starts at the top row
    path.write_text(
        f"image: {pgm.name}\nmode: trinary\nresolution: {RES}\norigin: [-10, -10, 0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    return path


def setUpModule():
    global W, M, M_GREY
    tmp = Path(tempfile.mkdtemp())
    M = write_map(tmp / "map.yaml")
    M_GREY = write_map(tmp / "grey.yaml", grey=True)
    W = tmp / "base.world"
    W.write_text('<sdf version="1.9"><world name="warehouse"><physics name="5ms" type="ignored"/></world></sdf>')


def xy(p):
    return (p["x"], p["y"])


class Worldgen(unittest.TestCase):
    def test_same_seed_same_world(self):
        self.assertEqual(generate(7, W, M), generate(7, W, M))
        self.assertNotEqual(generate(7, W, M)[1], generate(8, W, M)[1])

    def test_scenario_is_valid(self):
        for seed in range(20):
            sdf, sc = generate(seed, W, M)
            self.assertGreaterEqual(math.dist(xy(sc["start"]), xy(sc["goal"])), 6.0)
            self.assertEqual(sc["time_limit_s"], 60 + 8 * sc["path_length_m"])
            self.assertGreaterEqual(sc["path_length_m"], 6.0)
            for p in sc["props"]:
                self.assertGreaterEqual(math.dist(xy(p), xy(sc["start"])), 1.5)
                self.assertGreaterEqual(math.dist(xy(p), xy(sc["goal"])), 1.5)
                self.assertIn(p["model"], PROPS)
            root = ET.fromstring(sdf)
            self.assertEqual(len(root.findall("world/include") + root.findall("world/model")), len(sc["props"]))
            self.assertEqual(root.findtext("world/physics/dart/collision_detector"), "bullet")
            plugins = [p.get("filename") for p in root.iter("plugin")]
            self.assertIn("gz-sim-cpu-lidar-system", plugins)
            self.assertIn("gz-sim-contact-system", plugins)

    def test_overrides_win(self):
        ov = {"start": {"x": -5, "y": -5, "yaw": 0}, "goal": {"x": 6, "y": 6, "yaw": 0},
              "props": [{"name": "prop_0", "model": "Toolbox", "x": 0, "y": 8, "yaw": 0}], "lidar_noise": 0.0}
        sc = generate(1, W, M, ov)[1]
        self.assertEqual((sc["start"], sc["goal"], sc["props"], sc["lidar_noise"], sc["route_props"]),
                         (ov["start"], ov["goal"], ov["props"], 0.0, 0))

    def test_route_prop_sits_on_the_route(self):
        # the only way from left to right is over the top of the wall, so 30-70 % of the path is well above y = -1
        sc = generate(3, W, M, {"route_props": 1, "n_props": 0,
                                "start": {"x": -5, "y": -5, "yaw": 0}, "goal": {"x": 6, "y": -5, "yaw": 0}})[1]
        self.assertEqual(len(sc["props"]), 1)
        self.assertGreater(sc["props"][0]["y"], -1.0)
        self.assertGreater(sc["path_length_m"], 20.0)

    def test_impossible_world_raises(self):
        with self.assertRaises(WorldgenError):  # goal inside the wall
            generate(1, W, M, {"goal": {"x": 3.0, "y": 0.0, "yaw": 0}})
        with self.assertRaises(WorldgenError):  # the gap over the wall is closed by props
            generate(1, W, M, {"start": {"x": -5, "y": 8, "yaw": 0}, "goal": {"x": 6, "y": 8, "yaw": 0},
                               "props": [{"name": f"prop_{i}", "model": "Construction Barrel",
                                          "x": 3.0, "y": 5.5 + i, "yaw": 0} for i in range(5)]})

    def test_unknown_cells_are_blocked(self):
        g = load_map(M_GREY)  # the square x, y in 6..8 is 205 (unknown) in this one
        col, row = round((7 - g.origin[0]) / g.resolution), round((7 - g.origin[1]) / g.resolution)
        self.assertFalse(g.free[row][col])
        self.assertTrue(load_map(M).free[row][col])

    def test_local_models_are_opt_in_and_use_model_uris(self):
        local = sorted(m for m in PROPS if "uri" in PROPS[m])
        self.assertTrue(local)
        for seed in range(10):  # never picked unless asked for
            self.assertFalse({p["model"] for p in generate(seed, W, M)[1]["props"]} & set(local))
        sdf, _ = generate(3, W, M, {"prop_models": local, "n_props": 3, "route_props": 0})
        uris = [i.findtext("uri") for i in ET.fromstring(sdf).iter("include")]
        self.assertEqual(len(uris), 3)
        self.assertTrue(all(u.startswith("model://") for u in uris), uris)

    def test_shapes_have_a_size_of_their_own(self):
        seen = {"Box": set(), "Cylinder": set()}
        for seed in range(10):
            sdf, sc = generate(seed, W, M, {"prop_models": ["Box", "Cylinder"], "n_props": 4})
            models = {m.get("name"): m for m in ET.fromstring(sdf).iter("model")}
            for p in sc["props"]:
                seen[p["model"]].add(tuple(p["size"]))
                for v, (lo, hi) in zip(p["size"], PROPS[p["model"]]["sizes"], strict=True):
                    self.assertTrue(lo <= v <= hi, p)
                m = models[p["name"]]
                self.assertEqual(m.findtext("static"), "true")
                x, y, z, _, _, yaw = map(float, m.findtext("pose").split())
                self.assertEqual((x, y, yaw), (p["x"], p["y"], p["yaw"]))
                self.assertAlmostEqual(z - p["size"][-1] / 2, 0.034, places=3)  # it stands on the floor
                for kind in ("collision", "visual"):  # the lidar and the camera meet the same shape
                    g = m.find(f"link/{kind}/geometry")
                    if p["model"] == "Box":
                        self.assertEqual([float(v) for v in g.findtext("box/size").split()], p["size"])
                    else:
                        self.assertEqual([float(g.findtext(f"cylinder/{k}")) for k in ("radius", "length")], p["size"])
        self.assertTrue(all(len(s) > 5 for s in seen.values()), seen)

    def test_extent_is_the_farthest_point_from_the_origin(self):
        self.assertAlmostEqual(worldgen.extent({"model": "Box", "size": [0.6, 0.8, 1.0]}), 0.5)
        self.assertAlmostEqual(worldgen.extent({"model": "Cylinder", "size": [0.2, 1.0]}), 0.2)
        self.assertAlmostEqual(worldgen.extent({"model": "Toolbox"}), PROPS["Toolbox"]["radius"])

    def test_the_image_holds_every_fuel_prop(self):
        dockerfile = (Path(__file__).parents[1] / "Dockerfile").read_text()
        for name, kind in PROPS.items():
            if "uri" not in kind and "sizes" not in kind:
                with self.subTest(name):
                    self.assertIn(f'"{kind.get("owner", "jrivero")}/models/{name}"', dockerfile)

    def test_a_given_shape_needs_a_valid_size(self):
        at = {"name": "prop_0", "x": 0, "y": 8, "yaw": 0}
        for bad in ({"model": "Box"}, {"model": "Box", "size": [1, 1]}, {"model": "Box", "size": [1, 0, 1]},
                    {"model": "Cylinder", "size": "big"}, {"model": "Toolbox", "size": [1, 1, 1]}):
            with self.subTest(bad), self.assertRaises(WorldgenError):
                generate(1, W, M, {"props": [{**at, **bad}]})

    def test_block_collisions_become_the_visual_mesh(self):
        # The big rack's collision is a solid block; the map shows open floor under it
        base = W.with_name("rack.world")
        base.write_text('<sdf version="1.9"><world name="warehouse">'
                        '<model name="rack_1"><include><uri>model://aws_robomaker_warehouse_ShelfF_01</uri></include>'
                        '<pose>-5.8 -0.96 0 0 0 0</pose></model>'
                        '<model name="can_1"><include><uri>model://aws_robomaker_warehouse_TrashCanC_01</uri></include>'
                        '</model></world></sdf>')
        world = ET.fromstring(generate(1, base, M, {"n_props": 0, "route_props": 0})[0]).find("world")
        rack, can = (world.find(f"model[@name='{n}']") for n in ("rack_1", "can_1"))
        self.assertIsNone(rack.find("include"))
        self.assertEqual(rack.findtext("pose"), "-5.8 -0.96 0 0 0 0")
        self.assertEqual(rack.findtext("static"), "true")
        visual = "model://aws_robomaker_warehouse_ShelfF_01/meshes/aws_robomaker_warehouse_ShelfF_01_visual.DAE"
        self.assertEqual(rack.findtext("link/collision/geometry/mesh/uri"), visual)
        self.assertEqual(rack.findtext("link/visual/geometry/mesh/uri"), visual)
        self.assertIsNotNone(can.find("include"))  # the others stay as they are

    def test_unknown_override_key_raises(self):
        with self.assertRaises(WorldgenError):  # a typing mistake must not quietly run some other world
            generate(1, W, M, {"n_prop": 0})

    def test_scenario_of_a_run_replays_it(self):
        sdf, sc = generate(5, W, M)
        self.assertEqual(generate(99, W, M, sc), (sdf, {**sc, "seed": 99, "route_props": 0}))

    def test_the_planner_voxel_is_kept_for_a_replay(self):
        self.assertNotIn("planner_voxel_m", generate(5, W, M)[1])
        sc = generate(5, W, M, {"planner_voxel_m": 0.3})[1]
        self.assertEqual(sc["planner_voxel_m"], 0.3)
        self.assertEqual(generate(5, W, M, sc)[1]["planner_voxel_m"], 0.3)
        for bad in (0, -1, "0.3", None, True):
            with self.subTest(bad), self.assertRaises(WorldgenError):
                generate(5, W, M, {"planner_voxel_m": bad})

    def test_too_many_props_raise_instead_of_looping(self):
        with mock.patch.object(worldgen, "MAX_ATTEMPTS", 3), self.assertRaises(WorldgenError):  # 200 take 15 s
            generate(1, W, M, {"n_props": 150})

    def test_unknown_prop_model_raises(self):
        with self.assertRaises(WorldgenError):
            generate(1, W, M, {"prop_models": ["No Such Model"]})

    def test_a_sampled_world_keeps_a_metre_of_room(self):
        g = load_map(M)
        walls = [(-10 + (c + 0.5) * RES, -10 + (r + 0.5) * RES)
                 for r, row in enumerate(g.free) for c, free in enumerate(row) if not free]
        for seed in range(1, 21):
            sc = generate(seed, W, M)[1]
            for end in (sc["start"], sc["goal"]):
                self.assertGreaterEqual(min(math.dist(xy(end), w) for w in walls), 1.0, (seed, end))
                for p in sc["props"]:
                    self.assertGreaterEqual(math.dist(xy(end), xy(p)) - worldgen.extent(p), 1.0, (seed, p))

    def test_no_sampled_prop_stands_by_the_way(self):
        g, _, roomy = worldgen._floor(M, worldgen.ROOM)
        counts = set()
        for seed in range(1, 21):
            sc = generate(seed, W, M)[1]
            counts.add(len(sc["props"]))
            self.assertEqual(sc["route_props"], 0)  # a prop on the way is for a scenario file to ask for
            way = worldgen._path(g, roomy, [], sc["start"], sc["goal"], worldgen.ROOM)[0]
            for p in sc["props"]:
                near = min(math.dist(worldgen._centre(g, c), xy(p)) for c in way) - worldgen.extent(p)
                self.assertGreater(near, 1.0, (seed, p))
        self.assertEqual((min(counts), max(counts)), (4, 10))  # and there are as many of them as before

    def test_a_world_given_in_full_only_needs_room_for_the_robot(self):
        close = {"start": {"x": 4.1, "y": 0.1, "yaw": 0}, "goal": {"x": 4.1, "y": 8.1, "yaw": 0}}  # 1 m from the wall
        self.assertEqual(generate(1, W, M, {**close, "props": []})[1]["start"], close["start"])
        with self.assertRaises(WorldgenError):
            generate(1, W, M, close)  # the props are sampled, so the world is, and it wants more room

    def test_the_scenario_files_hold_known_keys_and_models(self):
        files = {f.name: json.loads(f.read_text()) for f in (Path(__file__).parent / "scenarios").glob("*.json")}
        for name, ov in files.items():
            with self.subTest(name):
                self.assertLessEqual(set(ov), OVERRIDES)
                for model in [p["model"] for p in ov.get("props", [])] + ov.get("prop_models", []):
                    self.assertIn(model, PROPS)
        self.assertIn("Toolbox", [p["model"] for p in files["pinned_collision.json"]["props"]])

    def test_film_adds_a_camera_and_two_marks_and_changes_nothing_else(self):
        sdf, sc = generate(7, W, M)
        before, after = (ET.fromstring(s).find("world") for s in (sdf, film(sdf, sc)))
        added = {m.get("name"): m for m in after.findall("model")}
        self.assertEqual(set(added) - {m.get("name") for m in before.findall("model")},
                         {"film_overview", "film_start", "film_goal"})
        self.assertEqual(len(after), len(before) + 3)
        for name in ("start", "goal"):
            self.assertEqual([float(v) for v in added[f"film_{name}"].findtext("pose").split()[:2]], list(xy(sc[name])))
        for m in ("film_overview", "film_start", "film_goal"):
            self.assertEqual(added[m].findtext("static"), "true")
            self.assertIsNone(added[m].find(".//collision"))  # nothing the robot or its lidar can meet
        for m in ("film_start", "film_goal"):  # a disc on the floor, and a ball above the racks for a mark in a rack bay
            self.assertEqual([v.get("name") for v in added[m].iter("visual")], ["disc", "ball"])
        self.assertEqual(added["film_overview"].find(".//sensor").get("type"), "camera")


SC = {"goal_tolerance_m": 0.5, "time_limit_s": 100.0}
BASE = dict(sc=SC, ready=True, sim_t=50.0, t_goal=10.0, dist=3.0, contact=None, stack_alive=True, wall_left=100.0)


class Judge(unittest.TestCase):
    def test_verdict(self):
        def v(**kw):
            return verdict(**{**BASE, **kw})
        self.assertIsNone(v())
        self.assertEqual(v(dist=0.4), ("passed", ""))
        self.assertEqual(v(contact="prop_2"), ("failed", "collision"))
        self.assertEqual(v(contact="prop_2", dist=0.4), ("failed", "collision"))
        self.assertEqual(v(sim_t=110.1), ("failed", "timeout"))
        self.assertIsNone(v(sim_t=110.0))
        self.assertEqual(v(stack_alive=False, dist=0.4), ("error", "stack_died"))
        self.assertEqual(v(wall_left=0.0), ("error", "wall_timeout"))
        self.assertEqual(v(ready=False, t_goal=None, dist=None, sim_t=120.1), ("error", "not_ready"))
        self.assertIsNone(v(ready=False, t_goal=None, dist=None, sim_t=60.0))
        self.assertEqual(EXIT, {"passed": 0, "failed": 1, "error": 2})

    def test_other_model(self):
        robot = "summit_xl::base_footprint::chassis_collision"
        wheel = "summit_xl::front_left_wheel_link::c"
        self.assertEqual(other_model(robot, "prop_2::link::collision"), "prop_2")
        self.assertEqual(other_model("prop_2::link::collision", robot), "prop_2")
        self.assertIsNone(other_model(wheel, "aws_robomaker_warehouse_GroundB_01_001::link::collision"))
        self.assertEqual(other_model(wheel, "aws_robomaker_warehouse_ShelfE_01_002::link::collision"),
                         "aws_robomaker_warehouse_ShelfE_01_002")
        self.assertIsNone(other_model(robot, wheel))

    def test_run_params(self):
        base = {"localizer_node": {"ros__parameters": {"amcl": {"initial_pose": {
            "x": 0.0, "y": 0.0, "yaw": 0.0, "std_dev_xy": 0.05}}}},
            "maps_manager_node": {"ros__parameters": {"navmap": {"obstacles": {"downsample_resolution": 0.1}}}}}
        voxel = lambda p: p["maps_manager_node"]["ros__parameters"]["navmap"]["obstacles"]["downsample_resolution"]  # noqa: E731
        start = {"x": 1.5, "y": -2.0, "yaw": 0.7}
        out = run_params(base, {"start": start})
        self.assertEqual(out["localizer_node"]["ros__parameters"]["amcl"]["initial_pose"], {**start, "std_dev_xy": 0.05})
        self.assertEqual(voxel(out), 0.1)
        self.assertEqual(voxel(run_params(base, {"start": start, "planner_voxel_m": 0.3})), 0.3)
        self.assertEqual(voxel(base), 0.1)
        self.assertEqual(base["localizer_node"]["ros__parameters"]["amcl"]["initial_pose"]["x"], 0.0)

    def test_only_the_toolbox_world_keeps_the_planner_that_misses_it(self):
        here = Path(__file__).parent
        self.assertRegex((here / "easynav.params.yaml").read_text(), r"\n        downsample_resolution: 0\.1 ")
        asks = {f.name: json.loads(f.read_text()).get("planner_voxel_m") for f in (here / "scenarios").glob("*.json")}
        self.assertEqual({n: v for n, v in asks.items() if v is not None}, {"pinned_collision.json": 0.3})


class Film(unittest.TestCase):
    def test_each_camera_has_the_service_the_test_calls(self):
        """Three files name the two recording services: the robot, the world and the test."""
        sdf, sc = generate(7, W, M)
        cameras = {"chase": (Path(__file__).parent / "summit_e2e.urdf.xacro").read_text(), "overview": film(sdf, sc)}
        ET.fromstring(cameras["chase"])  # xacro reads it as XML: a "--" inside a comment stops the launch
        calls = []

        def gz(cmd, **kw):  # Gazebo is not on the host
            calls.append(cmd)
            return subprocess.CompletedProcess(cmd, 0, "data: true\n", "")

        with mock.patch("subprocess.run", gz):
            record(True)
            record(False)
        self.assertEqual(len(calls), 4)
        for cmd, cam in zip(calls, FILM * 2):
            self.assertEqual(cmd[:3], ["gz", "service", "-s"])
            self.assertIn(f"<service>{cmd[3].lstrip('/')}</service>", cameras[cam])
        self.assertIn("start: true", calls[0][-1])
        self.assertIn("stop: true", calls[-1][-1])


class Harness(unittest.TestCase):
    def test_a_crash_is_a_harness_error_not_a_failed_test(self):
        import subprocess
        with tempfile.TemporaryDirectory() as tmp:
            r = subprocess.run([sys.executable, str(Path(__file__).parent / "run_scenario.py"), "--out", tmp,
                                "--overrides", tmp + "/missing.json"], capture_output=True, text=True)
        self.assertEqual(r.returncode, EXIT["error"], r.stderr[-300:])


FAKE_DOCKER = r"""#!/bin/bash
# Stands in for the docker CLI. It logs every call and keeps its "containers" as files in $FAKE/c.
echo "$*" >> "$FAKE/log"
arg_after() { local want=$1 prev=; shift; for a in "$@"; do [ "$prev" = "$want" ] && { echo "$a"; return; }; prev=$a; done; }
host_of() { local t=$1; shift; for a in "$@"; do case $a in *:"$t") echo "${a%:"$t"}"; return ;; esac; done; }
case $1 in
  ps)
    n=$(printf '%s\n' "$@" | sed -n 's/^name=^\(.*\)\$$/\1/p')
    if [ -e "$FAKE/c/$n" ]; then
      case " $* " in *" -aq "*) echo x ;; *) [ "$(cat "$FAKE/c/$n")" = running ] && echo x ;; esac
    fi ;;
  run)
    n=$(arg_after --name "$@")
    case $n in
      insaion-agent)
        [ -e "$FAKE/agent_fail" ] && exit 125
        state=$(host_of /var/lib/insaion-agent "$@")
        mkdir -p "$state/cache" && echo x > "$state/cache/left_by_the_agent"
        [ -e "$FAKE/agent_new_token" ] && cat "$FAKE/agent_new_token" > "$state/device_token.txt"
        if [ -e "$FAKE/agent_dies" ]; then echo exited > "$FAKE/c/$n"; else echo running > "$FAKE/c/$n"; fi
        echo x ;;
      e2e-sim)
        echo running > "$FAKE/c/$n"
        out=$(host_of /out "$@"); shm=$(host_of /dev/shm "$@")
        [ "$shm" = /dev/shm ] || echo x > "$shm/fastdds_left_by_the_sim"
        rc=$(cat "$FAKE/sim_rc" 2>/dev/null || echo 0)
        echo '{"seed": 1, "start": {"x": 0, "y": 0}, "goal": {"x": 1, "y": 1}, "path_length_m": 1.4, "props": [], "route_props": 0}' > "$out/scenario.json"
        status=passed; [ "$rc" = 0 ] || status=failed
        echo "{\"status\": \"$status\", \"reason\": \"\", \"start_utc\": \"a\", \"end_utc\": \"b\"}" > "$out/result.json"
        if [ -e "$FAKE/sim_hangs" ]; then touch "$FAKE/sim_started"; sleep 60; fi
        rm -f "$FAKE/c/$n"; exit "$rc" ;;
      *)  # a helper container: run its shell script on the folders that were mounted, and only on those
        script= rest=() prev= seen=
        for a in "$@"; do
          if [ -n "$seen" ]; then rest+=("$a"); elif [ "$prev" = -c ]; then script=$a seen=1; fi
          prev=$a
        done
        prev=
        for a in "$@"; do
          if [ "$prev" = -v ]; then
            host=${a%%:*} cont=${a#*:}; cont=${cont%:ro}
            [[ $host == "$FAKE_ROOT"/* ]] || exit 97
            script=${script// $cont/ $host}
          fi
          prev=$a
        done
        set -f
        for w in $script; do case $w in /*) [[ $w == "$FAKE_ROOT"/* ]] || exit 97 ;; esac; done
        set +f
        sh -c "$script" "${rest[@]}" ;;
    esac ;;
  stop|kill) n=${*: -1}; if [ "$n" = e2e-sim ]; then rm -f "$FAKE/c/$n"; elif [ -e "$FAKE/c/$n" ]; then echo exited > "$FAKE/c/$n"; fi ;;
  logs) cat "$FAKE/agent_logs" 2>/dev/null ;;
  inspect) cat "$FAKE/agent_rc" 2>/dev/null || echo 0 ;;
  rm) rm -f "$FAKE/c/${*: -1}" ;;
esac
exit 0
"""
UPLOADED = "[ExitUpload] Recording uploaded (batch 5a2f).\n"  # the agent's line, as INSAION documents it


class Job(unittest.TestCase):
    """run_job.sh with stand-ins for docker and pass: what it starts, stops and leaves, and its exit code."""

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.fake, self.run_dir, bin_ = self.tmp / "fake", self.tmp / "run", self.tmp / "bin"
        for d in (self.fake / "c", self.fake / "store", self.run_dir, bin_):
            d.mkdir(parents=True)
        (self.fake / "log").write_text("")
        (bin_ / "docker").write_text(FAKE_DOCKER)
        (bin_ / "pass").write_text('#!/bin/sh\n[ "$1" = show ] && cat "$FAKE/store/$2"\n')
        (bin_ / "sleep").write_text('#!/bin/sh\n[ "$1" = 15 ] && exit 0  # the wait for the agent\nexec /bin/sleep "$@"\n')
        for f in bin_.iterdir():
            f.chmod(0o755)
        self.script = shutil.copy(Path(__file__).parent.parent / "run_job.sh", self.tmp)
        self.canary = uuid.uuid4().hex  # stands for the device token; made here so that no file holds one
        (self.fake / "store/id").write_text("dev-1\n")
        (self.fake / "store/token").write_text(self.canary + "\n")
        keep = {k: v for k, v in os.environ.items() if not k.startswith(("INSAION_", "BASH_ENV"))}
        self.env = {**keep, "PATH": f"{bin_}:{os.environ['PATH']}", "FAKE": str(self.fake), "FAKE_ROOT": str(self.tmp),
                    "JOB_TMP": str(self.run_dir), "TMPDIR": str(self.run_dir), "SIM_IMAGE": "sim-image",
                    "AGENT_IMAGE": "agent-image"}
        self.agent = {f"INSAION_PASS_{k.upper()}": k for k in ("id", "token")}  # the names of the two entries

    def job(self, *args, **env):
        r = subprocess.run(["bash", self.script, *args], env={**self.env, **env}, capture_output=True, text=True,
                           timeout=120)
        return r.returncode, r.stdout + r.stderr

    def calls(self):
        return (self.fake / "log").read_text()

    def left(self):
        """What a job left behind: containers, and files in its temporary folder."""
        return sorted(f.name for f in (self.fake / "c").iterdir()), sorted(f.name for f in self.run_dir.iterdir())

    def test_without_credentials_the_test_runs_alone(self):
        rc, out = self.job("--seed", "1")
        self.assertEqual(rc, 0, out)
        self.assertIn("--name e2e-sim", self.calls())
        self.assertNotIn("--name insaion-agent", self.calls())
        self.assertEqual(self.left(), ([], ["e2e-job.lock"]))

    def folder(self):
        """The two files as registering a device leaves them, with a made-up token."""
        d = self.tmp / "device"
        d.mkdir(mode=0o700)
        (d / "device_id.txt").write_text("dev-1")
        (d / "device_token.txt").write_text(self.canary)
        return {"INSAION_CREDS_DIR": str(d)}

    def test_credentials_can_come_from_a_folder(self):
        (self.fake / "agent_logs").write_text(UPLOADED)
        rc, out = self.job("--seed", "1", **self.folder())
        self.assertEqual(rc, 0, out)
        self.assertIn("--name insaion-agent", self.calls())
        self.assertIn("upload    none: the test passed", out)
        self.assertEqual(self.left(), ([], ["e2e-job.lock"]))
        self.assertEqual((self.tmp / "device/device_token.txt").read_text(), self.canary)
        self.assertNotIn("changed", out)

    def test_a_token_the_agent_replaced_is_kept_in_the_folder(self):
        # The job's copy dies with the job; without this the device could not be used again
        (self.fake / "agent_logs").write_text(UPLOADED)
        new = uuid.uuid4().hex
        (self.fake / "agent_new_token").write_text(new)
        rc, out = self.job("--seed", "1", **self.folder())
        self.assertEqual(rc, 0, out)
        self.assertIn("changed the device token", out)
        self.assertEqual((self.tmp / "device/device_token.txt").read_text(), new)
        self.assertNotIn(new, out)
        self.assertEqual(self.left(), ([], ["e2e-job.lock"]))

    def test_a_passed_run_is_not_uploaded(self):
        rc, out = self.job("--seed", "1", **self.agent)
        self.assertEqual(rc, 0, out)
        self.assertIn("kill insaion-agent", self.calls())  # a stop would end the recording, and that uploads it
        self.assertNotIn("stop -t 360 insaion-agent", self.calls())
        self.assertEqual(self.left(), ([], ["e2e-job.lock"]))

    def test_a_run_without_a_verdict_is_uploaded(self):
        (self.fake / "agent_logs").write_text(UPLOADED)
        (self.fake / "sim_rc").write_text("2\n")
        rc, out = self.job("--seed", "1", **self.agent)
        self.assertEqual(rc, 2, out)
        self.assertIn("stop -t 360 insaion-agent", self.calls())
        self.assertNotIn("kill insaion-agent", self.calls())

    def test_a_failed_run_is_uploaded_and_nothing_is_left(self):
        (self.fake / "agent_logs").write_text(UPLOADED)
        (self.fake / "sim_rc").write_text("1\n")
        rc, out = self.job("--seed", "1", **self.agent)
        self.assertEqual(rc, 1, out)
        self.assertNotIn("kill insaion-agent", self.calls())
        self.assertIn("upload    uploaded", out)
        self.assertIn("stop -t 360 insaion-agent", self.calls())
        self.assertIn(UPLOADED.strip(), out)
        self.assertEqual(self.left(), ([], ["e2e-job.lock"]))
        shm = re.findall(r"-v (\S+):/dev/shm", self.calls())
        self.assertEqual(len(shm), 2, self.calls())
        self.assertEqual(shm[0], shm[1])  # the two containers share one folder ...
        self.assertNotEqual(shm[0], "/dev/shm")  # ... of the job, not the host's

    def test_a_signal_with_the_agent_running_still_stops_it_and_uploads(self):
        (self.fake / "agent_logs").write_text(UPLOADED)
        (self.fake / "sim_hangs").touch()
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            with self.subTest(sig.name):
                (self.fake / "log").write_text("")
                (self.fake / "sim_started").unlink(missing_ok=True)
                p = subprocess.Popen(["bash", self.script, "--seed", "1"], env={**self.env, **self.agent},
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
                deadline = time.monotonic() + 20
                while not (self.fake / "sim_started").exists() and time.monotonic() < deadline:
                    time.sleep(0.05)
                os.killpg(p.pid, sig)  # as Ctrl-C does: the whole group gets it
                self.assertEqual(p.wait(timeout=60), 128 + sig)
                self.assertIn("stop -t 360 insaion-agent", self.calls())
                self.assertIn(UPLOADED.strip(), next(self.tmp.glob("out/*/job.log")).read_text())
                self.assertEqual(self.left(), ([], ["e2e-job.lock"]))

    def test_the_token_in_the_log_is_exit_4(self):
        (self.fake / "agent_logs").write_text(f"[ExitUpload] Recording uploaded with {self.canary}\n")
        (self.fake / "sim_rc").write_text("1\n")
        rc, out = self.job("--seed", "1", **self.agent)
        self.assertEqual(rc, 4, out)
        self.assertEqual(self.left(), ([], ["e2e-job.lock"]))
        # The log is kept as an artifact on GitHub, which anyone can download: it must not outlive the job
        self.assertEqual(list(Path(self.script).parent.glob("out/*/job.log")), [])

    def test_an_agent_that_does_not_start_is_a_harness_error(self):
        for knob in ("agent_fail", "agent_dies"):
            with self.subTest(knob):
                (self.fake / "log").write_text("")
                (self.fake / knob).touch()
                rc, out = self.job("--seed", "1", **self.agent)
                (self.fake / knob).unlink()
                self.assertEqual(rc, 2, out)
                self.assertNotIn("--name e2e-sim", self.calls())  # no test that nothing records
                self.assertEqual(self.left(), ([], ["e2e-job.lock"]))

    def test_a_failed_run_that_is_not_uploaded_says_so(self):
        (self.fake / "sim_rc").write_text("1\n")
        rc, out = self.job("--seed", "1", **self.agent)  # agent exit 0 and no upload line: the switch is off
        self.assertEqual(rc, 1, out)
        self.assertIn("was not uploaded", out)
        (self.fake / "agent_logs").write_text("The recording is not uploaded: quota_exceeded\n")
        (self.fake / "agent_rc").write_text("75\n")
        rc, out = self.job("--seed", "1", **self.agent)
        self.assertEqual(rc, 1, out)
        self.assertIn("quota_exceeded", out)
        self.assertIn("was not uploaded", out)

    def test_harness_problems_exit_2_not_1(self):
        first = next(iter(self.agent))
        cases = {
            "--seed without a value": (["--seed"], {}),
            "scenario file missing": (["--scenario", str(self.tmp / "nope.json")], {}),
            "one credential variable alone": (["--seed", "1"], {first: self.agent[first]}),
            "pass entry missing": (["--seed", "1"], {**self.agent, first: "nope"}),
            "a folder and pass entries": (["--seed", "1"], {**self.agent, **self.folder()}),
            "a folder without the two files": (["--seed", "1"], {"INSAION_CREDS_DIR": str(self.tmp)}),
        }
        for name, (args, env) in cases.items():
            with self.subTest(name):
                (self.fake / "log").write_text("")
                rc, out = self.job(*args, **env)
                self.assertEqual(rc, 2, out)
                self.assertNotIn("--name", self.calls())  # no container was started
                self.assertLessEqual(set(self.left()[1]), {"e2e-job.lock"})
        (self.fake / "sim_rc").write_text("125\n")  # docker could not run the container: that is not a verdict
        rc, out = self.job("--seed", "1")
        self.assertEqual(rc, 2, out)

    def test_film_reaches_the_test_only_when_asked(self):
        self.assertEqual(self.job("--seed", "1")[0], 0)
        self.assertNotIn("--film", self.calls())
        rc, out = self.job("--film", "--seed", "2")
        self.assertEqual(rc, 0, out)
        self.assertIn("--seed 2 --out /out --film", self.calls())
        self.assertEqual(self.job("--film", "--seed")[0], 2)  # an option without its value is still refused

    def test_a_second_job_is_refused_while_the_first_runs(self):
        with open(self.run_dir / "e2e-job.lock", "w") as held:
            fcntl.flock(held, fcntl.LOCK_EX)
            rc, out = self.job("--seed", "1")
        self.assertEqual(rc, 2, out)
        self.assertEqual(self.calls(), "")  # it touched nothing of the first job

    def test_a_leftover_container_is_refused_by_name(self):
        (self.fake / "c/insaion-agent").write_text("exited")
        rc, out = self.job("--seed", "1")
        self.assertEqual(rc, 2, out)
        self.assertIn("insaion-agent", out)
        self.assertNotIn("--name", self.calls())


class Ci(unittest.TestCase):
    def test_a_run_id_gives_three_seeds_and_the_failing_world(self):
        a = runs(123)
        self.assertEqual(a, runs("123"))  # a re-run of the workflow repeats its worlds
        self.assertNotEqual(a, runs(124))
        self.assertEqual([r["red"] for r in a], [False, False, False, True])
        # Only the world the robot fails in needs the Fuel props, so only its job depends on Fuel being up
        self.assertEqual([r["build"] for r in a], ["--target base"] * 3 + [""])
        self.assertIn("pinned_collision.json", a[-1]["args"])
        self.assertEqual(len({r["name"] for r in a}), 4)  # the name is the job's and its artifact's
        for r in a:
            self.assertTrue((Path(__file__).parent.parent / r["args"].split("--scenario ")[1]).is_file(), r)

    def test_given_seeds_replace_the_random_ones_and_must_be_numbers(self):
        self.assertEqual([r["args"].split()[1] for r in runs(1, ["7", "42"])[:-1]], ["7", "42"])
        with self.assertRaises(ValueError):
            runs(1, ["7;id"])


if __name__ == "__main__":
    unittest.main()
