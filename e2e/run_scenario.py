#!/usr/bin/env python3
"""Run one scenario end to end. Exit 0 passed, 1 failed (the robot), 2 error (the harness)."""
import copy

EXIT = {"passed": 0, "failed": 1, "error": 2}
FLOOR = "aws_robomaker_warehouse_GroundB"
FILM = ("chase", "overview")  # the cameras of --film: on the robot (the xacro) and above the world (worldgen.film)


def verdict(*, sc, ready, sim_t, t_goal, dist, contact, stack_alive, wall_left, ready_limit_s=120.0):
    """None while the run goes on, else (status, reason). The first rule that matches wins."""
    if not stack_alive:
        return ("error", "stack_died")
    if wall_left <= 0:
        return ("error", "wall_timeout")
    if contact:
        return ("failed", "collision")
    if t_goal is not None:
        if dist is not None and dist <= sc["goal_tolerance_m"]:
            return ("passed", "")
        if sim_t - t_goal > sc["time_limit_s"]:  # simulation time: a slow machine cannot fail a test
            return ("failed", "timeout")
    if not ready and sim_t > ready_limit_s:
        return ("error", "not_ready")
    return None


def other_model(collision1, collision2, robot="summit_xl"):
    """The model the robot touches, from two scoped names (model::link::collision). None for the floor."""
    models = [c.split("::")[0] for c in (collision1, collision2)]
    others = [m for m in models if m != robot]
    if len(others) != 1 or others[0].startswith(FLOOR):
        return None
    return others[0]


def run_params(base, sc):
    """EasyNav's parameters for this run: the localizer starts where the robot is spawned."""
    start = sc["start"]
    out = copy.deepcopy(base)
    out["localizer_node"]["ros__parameters"]["amcl"]["initial_pose"].update(
        x=start["x"], y=start["y"], yaw=start["yaw"])
    if "planner_voxel_m" in sc:
        out["maps_manager_node"]["ros__parameters"]["navmap"]["obstacles"]["downsample_resolution"] = sc["planner_voxel_m"]
    return out


def record(start):
    """Start or stop the two film cameras. Gazebo writes film_<camera>.mp4 in its working folder when one stops."""
    import subprocess
    for cam in FILM:
        req = f'start: true, format: "mp4", save_filename: "film_{cam}.mp4"' if start else "stop: true"
        r = subprocess.run(["gz", "service", "-s", f"/film/{cam}/record_video", "--reqtype", "gz.msgs.VideoRecord",
                            "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", req],
                           capture_output=True, text=True)
        if "true" not in r.stdout:
            print(f"film: the {cam} camera did not {'start' if start else 'stop'}", flush=True)


def _watch(sc, launch, deadline, log, on_ready=None):
    """Send the goal once the stack is ready and judge the run. Returns (status, reason, facts)."""
    import atexit
    import math
    import threading
    import time

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from ros_gz_interfaces.msg import Contacts
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node("e2e_test", parameter_overrides=[Parameter("use_sim_time", value=True)])
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub_result = node.create_publisher(String, "/e2e/result", latched)
    pub_scenario = node.create_publisher(String, "/e2e/scenario", latched)
    pub_contact = node.create_publisher(String, "/e2e/contact", latched)
    pub_goal = node.create_publisher(PoseStamped, "/goal_pose", 1)
    seen = {"pose": None, "cloud": False, "contact": None}

    def on_contacts(msg):
        for c in msg.contacts:
            name = other_model(c.collision1.name, c.collision2.name)
            if name and not seen["contact"]:
                seen["contact"] = name
                pub_contact.publish(String(data=name))

    node.create_subscription(Odometry, "/ground_truth", lambda m: seen.update(pose=m.pose.pose.position), 10)
    node.create_subscription(PointCloud2, "/front_laser/points", lambda m: seen.update(cloud=True),
                             qos_profile_sensor_data)
    node.create_subscription(Contacts, "/e2e/contacts_gz", on_contacts, 50)
    tf = Buffer()
    TransformListener(tf, node)
    pub_scenario.publish(String(data=__import__("json").dumps(sc)))
    pub_result.publish(String(data="running"))
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()
    # Left spinning, that thread now and then crashes Python on its way out: exit code 139 after a verdict
    atexit.register(lambda: (rclpy.try_shutdown(), spin.join(5)))

    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.pose.position.x, goal.pose.position.y = float(sc["goal"]["x"]), float(sc["goal"]["y"])
    goal.pose.orientation.z, goal.pose.orientation.w = math.sin(sc["goal"]["yaw"] / 2), math.cos(sc["goal"]["yaw"] / 2)

    t_ready = t_goal = dist = first = None
    said = 0.0
    while True:
        time.sleep(0.1)
        sim_t = node.get_clock().now().nanoseconds / 1e9
        if sim_t > 0 and first is None:
            first = (sim_t, time.monotonic())
        if seen["pose"]:
            dist = math.hypot(seen["pose"].x - sc["goal"]["x"], seen["pose"].y - sc["goal"]["y"])
        if t_ready is None and sim_t > 0 and seen["pose"] and seen["cloud"] and pub_goal.get_subscription_count() \
                and tf.can_transform("map", "base_footprint", Time()):
            t_ready = sim_t
            print(f"ready at {sim_t:.1f} s of simulation time", file=log, flush=True)
            if on_ready:
                on_ready()
        if t_ready is not None and t_goal is None and sim_t >= t_ready + 2.0:
            goal.header.stamp = node.get_clock().now().to_msg()
            pub_goal.publish(goal)
            t_goal = sim_t
            print(f"goal sent at {sim_t:.1f} s, {dist:.1f} m away", file=log, flush=True)
        if sim_t - said >= 10.0:
            said = sim_t
            print(f"sim {sim_t:.0f} s, to goal {dist if dist is None else round(dist, 2)} m", file=log, flush=True)
        v = verdict(sc=sc, ready=t_ready is not None, sim_t=sim_t, t_goal=t_goal, dist=dist, contact=seen["contact"],
                    stack_alive=launch.poll() is None, wall_left=deadline - time.monotonic())
        if v:
            break
    pub_result.publish(String(data=v[0] if v[0] == "passed" else f"{v[0]}: {v[1]}"))
    time.sleep(3.0)  # let the recorder take the verdict and the last second of data
    rtf = (sim_t - first[0]) / (time.monotonic() - 3.0 - first[1]) if first and time.monotonic() - 3.0 > first[1] else None
    return v[0], v[1], {"sim_time_s": round(sim_t, 1), "rtf": rtf and round(rtf, 2),
                        "final_dist_m": dist and round(dist, 2),
                        "final_xy": seen["pose"] and [round(seen["pose"].x, 2), round(seen["pose"].y, 2)],
                        "contact": seen["contact"]}


def main(argv=None):
    import argparse
    import datetime
    import json
    import os
    import signal
    import subprocess
    import sys
    import time
    from pathlib import Path

    import yaml
    from ament_index_python.packages import get_package_share_directory

    from worldgen import WorldgenError, film, generate

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--overrides", type=Path, help="JSON file that fixes some or all scenario parameters")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--wall-limit", type=float, default=900.0, help="seconds of wall-clock time for the whole run")
    ap.add_argument("--film", action="store_true", help="record film_chase.mp4 and film_overview.mp4 (slow)")
    a = ap.parse_args(argv)
    here, out = Path(__file__).resolve().parent, a.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.monotonic()
    utc = lambda: datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")  # noqa: E731
    result = {"status": "error", "reason": "worldgen", "seed": a.seed, "start_utc": utc()}

    def finish():
        result.update(end_utc=utc(), wall_time_s=round(time.monotonic() - t0, 1))
        (out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        print(f'result: {result["status"]} {result["reason"]}'.rstrip(), flush=True)
        return EXIT[result["status"]]

    share = Path(get_package_share_directory("easynav_playground_summit_worlds"))
    try:
        sdf, sc = generate(a.seed, share / "worlds/small_warehouse.world", share / "maps/warehouse.yaml",
                           json.loads(a.overrides.read_text()) if a.overrides else None)
    except WorldgenError as e:
        print(f"worldgen: {e}", file=sys.stderr)
        return finish()
    if a.film:
        sdf = film(sdf, sc)
    (out / "world.sdf").write_text(sdf)
    (out / "scenario.json").write_text(json.dumps(sc, indent=2) + "\n")
    params = run_params(yaml.safe_load((here / "easynav.params.yaml").read_text()), sc)
    (out / "easynav.params.yaml").write_text(yaml.safe_dump(params))

    with open(out / "launch.log", "w") as log:
        launch = subprocess.Popen(
            ["ros2", "launch", str(here / "e2e.launch.yaml"), f"world:={out / 'world.sdf'}",
             f"params_file:={out / 'easynav.params.yaml'}", f"x:={sc['start']['x']}", f"y:={sc['start']['y']}",
             f"yaw:={sc['start']['yaw']}", f"lidar_noise:={sc['lidar_noise']}", f"film:={str(a.film).lower()}"],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True, cwd=out if a.film else None)
        try:
            # Rendering two more cameras in software made the simulation eight times slower where it was tried
            result["status"], result["reason"], facts = _watch(
                sc, launch, t0 + a.wall_limit * (10 if a.film else 1), sys.stdout,
                (lambda: record(True)) if a.film else None)
            result.update(facts)
            if a.film and launch.poll() is None:
                record(False)  # Gazebo writes the videos when the cameras stop, so before it is told to end
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(20)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
    return finish()


if __name__ == "__main__":
    import sys
    import traceback
    try:
        sys.exit(main())
    except Exception:  # a crash of the harness is not a failed test
        traceback.print_exc()
        sys.exit(EXIT["error"])
