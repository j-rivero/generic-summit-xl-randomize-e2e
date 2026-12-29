#!/usr/bin/env python3
"""Seed and parameters in, one SDF world and one scenario out. Same seed, same world."""
import argparse
import functools
import heapq
import json
import math
import random
import sys
import xml.etree.ElementTree as ET  # inputs are the installed playground world and our own output
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import yaml

ROBOT_RADIUS = 0.7  # EasyNav's inscribed radius for the Summit XL
ROOM = 1.0          # what a sampled start, goal and route keep from everything: EasyNav stops the robot at 0.8
CELL = 0.2          # grid used for sampling and for the path check
MAX_ATTEMPTS = 200
# Models whose collision is one solid block where the map, made with a rendering lidar, shows open
# floor between the uprights. The CPU lidar sees collisions only, so the robot would be sent into a
# wall it cannot see from afar. In the generated world their collision is their visual mesh.
BLOCK_COLLISIONS = ("aws_robomaker_warehouse_ShelfF_01",)
FUEL = "https://fuel.gazebosim.org/1.0/{}/models/{}"
# radius: the farthest point of the collision mesh from the model's origin, seen from above; height: of
# that mesh; z: lift so that it stands on the floor, whose top is at 0.034. Metres, from the meshes.
PROPS = {
    "Construction Cone": {"radius": 0.31, "height": 1.09, "z": 0.034},
    "Construction Barrel": {"radius": 0.51, "height": 1.55, "z": 0.034},
    "Toolbox": {"radius": 0.28, "height": 0.30, "z": 0.034},
    "Backpack": {"radius": 0.23, "height": 0.52, "z": 0.034},
    "Fire Extinguisher": {"radius": 0.14, "height": 0.43, "z": 0.041},
    "aws_robomaker_warehouse_TrashCanC_01": {"radius": 0.87, "height": 1.28, "z": 0.0},
    # Models of another owner on Fuel. The box and the pallet have their origin in their middle.
    "Cardboard box": {"radius": 0.33, "height": 0.30, "z": 0.184, "owner": "OpenRobotics"},
    "Euro pallet": {"radius": 0.72, "height": 0.144, "z": 0.106, "owner": "OpenRobotics"},
    "OfficeChairGrey": {"radius": 0.57, "height": 1.17, "z": 0.034, "owner": "OpenRobotics"},
    "AdjTable": {"radius": 0.90, "height": 0.81, "z": 0.034, "owner": "OpenRobotics"},
    "MaleVisitorOnPhone": {"radius": 0.46, "height": 1.75, "z": 0.034, "owner": "OpenRobotics"},
    # With a "uri": models the playground already installs, for when the Fuel props are not in the
    # image. Used only when "prop_models" names them. Sizes from their collision meshes.
    "aws_robomaker_warehouse_Bucket_01": {"radius": 0.77, "height": 1.40, "z": 0.0,
                                          "uri": "model://aws_robomaker_warehouse_Bucket_01"},
    "aws_robomaker_warehouse_PalletJackB_01": {"radius": 0.70, "height": 0.97, "z": 0.0,
                                               "uri": "model://aws_robomaker_warehouse_PalletJackB_01"},
    "aws_robomaker_warehouse_ClutteringA_01": {"radius": 1.40, "height": 1.12, "z": 0.0,
                                               "uri": "model://aws_robomaker_warehouse_ClutteringA_01"},
    "aws_robomaker_warehouse_ClutteringC_01": {"radius": 1.36, "height": 1.79, "z": 0.0,
                                               "uri": "model://aws_robomaker_warehouse_ClutteringC_01"},
    # Made here, no model needed: every one gets a size of its own, between these limits. A box is length,
    # width, height; a cylinder is radius, height. The lowest is 0.15: less is under EasyNav's floor cut.
    "Box": {"sizes": ((0.3, 1.2), (0.3, 0.8), (0.15, 1.5))},
    "Cylinder": {"sizes": ((0.08, 0.35), (0.3, 1.5))},
}
FLOOR_TOP = 0.034
STEPS = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]


class WorldgenError(Exception):
    pass


@dataclass(frozen=True)
class Grid:
    resolution: float
    origin: tuple  # x, y of the lower-left corner
    free: list     # free[row][col], row 0 at the lowest y; occupied and unknown are both False


def _read_pgm(path):
    data, tokens, i = path.read_bytes(), [], 0
    while len(tokens) < 4:  # magic, width, height, maxval; comments allowed between them
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            i = data.index(b"\n", i)
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval != 255 or tokens[0] not in (b"P5", b"P2"):
        raise WorldgenError(f"{path}: only 8-bit P5 or P2 maps are supported")
    px = data[i + 1:i + 1 + w * h] if tokens[0] == b"P5" else bytes(int(t) for t in data[i:].split())
    if len(px) != w * h:
        raise WorldgenError(f"{path}: truncated image")
    return w, h, px


@functools.lru_cache(maxsize=None)
def load_map(map_yaml: Path) -> Grid:
    meta = yaml.safe_load(Path(map_yaml).read_text())
    w, h, px = _read_pgm(Path(map_yaml).parent / meta["image"])
    limit = meta["free_thresh"]
    occ = (lambda v: v / 255) if meta.get("negate") else (lambda v: (255 - v) / 255)
    rows = [[occ(v) < limit for v in px[r * w:(r + 1) * w]] for r in range(h)]
    return Grid(meta["resolution"], (meta["origin"][0], meta["origin"][1]), rows[::-1])  # a PGM starts at the top


@functools.lru_cache(maxsize=None)
def _floor(map_yaml: Path, room: float):
    """Coarse cells whose centre is `room` or more from all the map shows, and those reachable from the origin."""
    g = load_map(map_yaml)
    k = round(CELL / g.resolution)
    rows, cols = len(g.free) // k, len(g.free[0]) // k
    free = [[all(all(g.free[r * k + i][c * k:(c + 1) * k]) for i in range(k)) for c in range(cols)] for r in range(rows)]
    n = math.ceil(room / CELL)
    far = room + (CELL - g.resolution) / math.sqrt(2)  # an occupied map cell can be that far from its coarse cell's centre
    disc = [(dr, dc) for dr in range(-n - 1, n + 2) for dc in range(-n - 1, n + 2) if math.hypot(dr, dc) * CELL < far]
    ok = [[True] * cols for _ in range(rows)]
    for r in range(rows):
        for c in range(cols):
            if not free[r][c]:
                for dr, dc in disc:
                    if 0 <= r + dr < rows and 0 <= c + dc < cols:
                        ok[r + dr][c + dc] = False
    for r in range(rows):  # the map's edge is a wall too
        for c in range(cols):
            if min(r, c, rows - 1 - r, cols - 1 - c) < n:
                ok[r][c] = False
    origin = _cell(g, 0.0, 0.0)
    if not (0 <= origin[0] < rows and 0 <= origin[1] < cols and ok[origin[0]][origin[1]]):
        raise WorldgenError("the map-frame origin is not free: nothing to anchor the sampling to")
    reach, todo = {origin}, deque([origin])
    while todo:
        r, c = todo.popleft()
        for dr, dc, _ in STEPS:
            nxt = (r + dr, c + dc)
            if nxt not in reach and ok[nxt[0]][nxt[1]]:
                reach.add(nxt)
                todo.append(nxt)
    return g, sorted(reach), reach


def extent(p):
    """How far a prop goes from its origin, seen from above."""
    if p["model"] == "Box":
        return math.hypot(*p["size"][:2]) / 2
    return p["size"][0] if p["model"] == "Cylinder" else PROPS[p["model"]]["radius"]


def _cell(g, x, y):
    return (int((y - g.origin[1]) // CELL), int((x - g.origin[0]) // CELL))


def _centre(g, cell):
    return (round(g.origin[0] + (cell[1] + 0.5) * CELL, 3), round(g.origin[1] + (cell[0] + 0.5) * CELL, 3))


def _path(g, reach, props, start, goal, room):
    """Cells of the shortest path and its length in metres, or None. Props block a disc of radius + room."""
    discs = [(p["x"], p["y"], extent(p) + room) for p in props]

    def blocked(cell):
        x, y = _centre(g, cell)
        return any(math.hypot(x - px, y - py) <= rad for px, py, rad in discs)

    a, b = _cell(g, start["x"], start["y"]), _cell(g, goal["x"], goal["y"])
    if blocked(a) or blocked(b):
        return None
    dist, prev, heap, seen = {a: 0.0}, {}, [(0.0, a)], {}
    while heap:
        d, cur = heapq.heappop(heap)
        if cur == b:
            cells = [cur]
            while cells[-1] != a:
                cells.append(prev[cells[-1]])
            return cells[::-1], d * CELL
        if d > dist[cur]:
            continue
        for dr, dc, cost in STEPS:
            nxt = (cur[0] + dr, cur[1] + dc)
            if nxt not in reach:
                continue
            if nxt not in seen:
                seen[nxt] = blocked(nxt)
            if not seen[nxt] and d + cost < dist.get(nxt, math.inf):
                dist[nxt], prev[nxt] = d + cost, cur
                heapq.heappush(heap, (d + cost, nxt))
    return None


def _attempt(rng, map_yaml, ov, sampled):
    """One sample of everything the overrides leave open. None when it breaks a rule."""
    room = ROOM if sampled else ROBOT_RADIUS
    g, cells, reach = _floor(map_yaml, room)
    spots = _floor(map_yaml, ROBOT_RADIUS)[1]  # props may stand where the robot fits, also where it has no room

    def pose(cell):
        x, y = _centre(g, cell)
        return {"x": x, "y": y, "yaw": round(rng.uniform(-math.pi, math.pi), 3)}

    start = ov.get("start") or pose(rng.choice(cells))
    goal = ov.get("goal") or pose(rng.choice(cells))
    if math.dist((start["x"], start["y"]), (goal["x"], goal["y"])) < 6.0:
        return None
    models = ov.get("prop_models") or sorted(m for m in PROPS if "uri" not in PROPS[m])
    lidar_noise = ov["lidar_noise"] if "lidar_noise" in ov else round(rng.uniform(0.0, 0.03), 4)
    way = [_centre(g, c) for c in _path(g, reach, [], start, goal, room)[0]]  # what the robot drives with no prop in it

    def prop(name):
        model = rng.choice(models)
        size = [round(rng.uniform(lo, hi), 2) for lo, hi in PROPS[model].get("sizes", ())]
        return {"name": name, "model": model, **({"size": size} if size else {})}

    def aside(p):
        # EasyNav steers round a prop, which no map shows, at 0.7 m and then stops itself at 0.8: none stands by the way
        return all(math.dist(c, (p["x"], p["y"])) > extent(p) + room for c in way)

    if "props" in ov:
        props, route_props = ov["props"], 0
        if sampled and not all(aside(p) for p in props):
            return None
    else:
        props = []

        def fits(p):
            return (min(math.dist((p["x"], p["y"]), (e["x"], e["y"])) for e in (start, goal)) >= 1.5
                    and all(math.dist((p["x"], p["y"]), (q["x"], q["y"])) >= extent(p) + extent(q) + 0.3
                            for q in props))

        for _ in range(ov["n_props"] if "n_props" in ov else rng.randint(4, 10)):
            new = prop(f"prop_{len(props)}")
            for _ in range(30):  # places tried for one prop
                p = {**new, **pose(rng.choice(spots))}
                if fits(p) and aside(p):
                    break
            else:
                return None
            props.append(p)
        route_props = ov.get("route_props", 0)
        for _ in range(route_props):  # asked for: on the path found without it, between 30 % and 70 % of its length
            found = _path(g, reach, props, start, goal, room)
            if not found:
                return None
            target, run = rng.uniform(0.3, 0.7) * found[1], 0.0
            for a, b in zip(found[0], found[0][1:]):
                run += math.dist(a, b) * CELL
                if run >= target:
                    break
            p = {**prop(f"prop_{len(props)}"), **pose(b)}
            if not fits(p):
                return None
            props.append(p)
    if (route_props or not sampled) and not _path(g, reach, props, start, goal, room):  # else the way itself is free
        return None
    # the robot's own shortest way, which is there when the roomier one is: a replay then gives the same numbers
    length = round(_path(g, _floor(map_yaml, ROBOT_RADIUS)[2], props, start, goal, ROBOT_RADIUS)[1], 2)
    return {"start": start, "goal": goal, "props": props, "lidar_noise": lidar_noise, "route_props": route_props,
            "path_length_m": length, "time_limit_s": 60 + 8 * length, "goal_tolerance_m": 0.5}


def _shape(p):
    model = ET.Element("model", name=p["name"])
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f'{p["x"]} {p["y"]} {round(FLOOR_TOP + p["size"][-1] / 2, 4)} 0 0 {p["yaw"]}'
    link = ET.SubElement(model, "link", name="link")
    for kind in ("collision", "visual"):
        part = ET.SubElement(link, kind, name=kind)
        shape = ET.SubElement(ET.SubElement(part, "geometry"), p["model"].lower())
        if p["model"] == "Box":
            ET.SubElement(shape, "size").text = " ".join(map(str, p["size"]))
        else:
            for tag, v in zip(("radius", "length"), p["size"]):
                ET.SubElement(shape, tag).text = str(v)
    rgb = "0.55 0.38 0.2" if p["model"] == "Box" else "0.9 0.55 0.05"  # cardboard, and the yellow of a post
    material = ET.SubElement(part, "material")
    for tag in ("ambient", "diffuse"):
        ET.SubElement(material, tag).text = f"{rgb} 1"
    return model


def _world(base_world, props):
    root = ET.parse(base_world).getroot()
    world = root.find("world")
    physics = world.find("physics")
    if physics is None:
        physics = ET.SubElement(world, "physics", name="default", type="ignored")
    dart = physics.find("dart")
    if dart is None:
        dart = ET.SubElement(physics, "dart")
    for old in dart.findall("collision_detector"):
        dart.remove(old)
    ET.SubElement(dart, "collision_detector").text = "bullet"  # the CPU lidar needs it
    for filename, name in (("gz-sim-cpu-lidar-system", "gz::sim::systems::CpuLidar"),
                           ("gz-sim-contact-system", "gz::sim::systems::Contact")):
        ET.SubElement(world, "plugin", filename=filename, name=name)
    for model in world.findall("model"):
        inc = model.find("include")
        name = (inc.findtext("uri") or "").strip().removeprefix("model://") if inc is not None else None
        if name in BLOCK_COLLISIONS:
            model.remove(inc)
            ET.SubElement(model, "static").text = "true"
            link = ET.SubElement(model, "link", name="link")
            for kind in ("collision", "visual"):
                mesh = ET.SubElement(ET.SubElement(ET.SubElement(link, kind, name=kind), "geometry"), "mesh")
                ET.SubElement(mesh, "uri").text = f"model://{name}/meshes/{name}_visual.DAE"
    for p in props:
        if "size" in p:
            world.append(_shape(p))
            continue
        kind = PROPS[p["model"]]
        inc = ET.SubElement(world, "include")
        ET.SubElement(inc, "name").text = p["name"]
        ET.SubElement(inc, "uri").text = kind.get("uri", FUEL.format(kind.get("owner", "jrivero"), p["model"]))
        ET.SubElement(inc, "pose").text = f'{p["x"]} {p["y"]} {kind["z"]} 0 0 {p["yaw"]}'
        ET.SubElement(inc, "static").text = "true"
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


# For --film, and for this warehouse: a camera high above the floor that looks down, whose near plane
# cuts off everything above 6 m (the lamps), and a mark on the start and on the goal: a disc just above
# the floor (its top is at z = 0.034) and a ball under the cut, because the camera cannot see the floor
# of a rack bay. They have no collision, so the robot and its lidar cannot meet them.
OVERVIEW = """<model name="film_overview"><static>true</static><pose>0 0 120 0 1.5708 0</pose><link name="link">
<sensor name="camera" type="camera"><topic>film/overview/image</topic><update_rate>5</update_rate>
<camera><horizontal_fov>0.228</horizontal_fov><image><width>1280</width><height>720</height></image>
<clip><near>114</near><far>125</far></clip></camera>
<plugin filename="gz-sim-camera-video-recorder-system" name="gz::sim::systems::CameraVideoRecorder">
<service>film/overview/record_video</service><use_sim_time>true</use_sim_time><fps>5</fps><bitrate>1000000</bitrate>
</plugin></sensor></link></model>"""
MATERIAL = "<material><ambient>{0} 1</ambient><diffuse>{0} 1</diffuse><emissive>{0} 1</emissive></material>"
MARK = """<model name="film_{name}"><static>true</static><pose>{x} {y} 0 0 0 0</pose><link name="link">
<visual name="disc"><pose>0 0 0.045 0 0 0</pose>
<geometry><cylinder><radius>{radius}</radius><length>0.01</length></cylinder></geometry>{material}</visual>
<visual name="ball"><pose>0 0 5.65 0 0 0</pose>
<geometry><sphere><radius>0.3</radius></sphere></geometry>{material}</visual>
</link></model>"""


def film(sdf, sc):
    """The same world with the camera of --film above it, a green mark on the start and a red one on the goal."""
    root = ET.fromstring(sdf)
    world = root.find("world")
    world.append(ET.fromstring(OVERVIEW))
    for name, rgb, radius in (("start", "0 0.6 0", 0.45), ("goal", "0.8 0 0", sc["goal_tolerance_m"])):
        world.append(ET.fromstring(MARK.format(name=name, material=MATERIAL.format(rgb), radius=radius, **sc[name])))
    ET.indent(root)
    return ET.tostring(root, encoding="unicode")


# What an overrides file may hold: the first row is read; the second is what the scenario.json of a
# run holds besides, so that a run can be replayed from that file.
OVERRIDES = {"start", "goal", "props", "prop_models", "n_props", "route_props", "lidar_noise", "planner_voxel_m",
             "seed", "path_length_m", "time_limit_s", "goal_tolerance_m"}


def generate(seed, base_world, map_yaml, overrides=None):
    ov = overrides or {}
    if set(ov) - OVERRIDES:
        raise WorldgenError(f"unknown keys in the overrides: {sorted(set(ov) - OVERRIDES)}")
    # A world given in full, a pinned one or the scenario.json of a run, is taken as it is: it only has to fit the robot
    sampled = not all(k in ov for k in ("start", "goal", "props"))
    room = ROOM if sampled else ROBOT_RADIUS
    g, _, reach = _floor(Path(map_yaml), room)
    for key in ("start", "goal"):
        if key in ov and _cell(g, ov[key]["x"], ov[key]["y"]) not in reach:
            raise WorldgenError(f"the given {key} is not on floor {room} m from all the map shows and reachable from its origin")
    for model in [p["model"] for p in ov.get("props", [])] + list(ov.get("prop_models", [])):
        if model not in PROPS:
            raise WorldgenError(f"unknown prop model: {model}")
    voxel = ov.get("planner_voxel_m", 0.1)  # not of the world: run_scenario.py gives it to EasyNav
    if type(voxel) not in (int, float) or voxel <= 0:
        raise WorldgenError(f"planner_voxel_m is a size above 0 in metres, not {voxel}")
    for p in ov.get("props", []):
        size, limits = p.get("size", []), PROPS[p["model"]].get("sizes", ())
        if not isinstance(size, list) or len(size) != len(limits) or not all(
                isinstance(v, (int, float)) and v > 0 for v in size):
            raise WorldgenError(f'{p["name"]}: a {p["model"]} takes {len(limits)} sizes above 0, not {size}')
    rng = random.Random(seed)
    for _ in range(MAX_ATTEMPTS if sampled else 1):
        sc = _attempt(rng, Path(map_yaml), ov, sampled)
        if sc:
            return _world(base_world, sc["props"]), {"seed": seed, **sc, **{k: ov[k] for k in ("planner_voxel_m",) if k in ov}}
    raise WorldgenError(f"no valid world for seed {seed} with these overrides: no path from start to goal")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--base-world", type=Path, required=True)
    ap.add_argument("--map", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--overrides", type=Path)
    a = ap.parse_args(argv)
    try:
        sdf, sc = generate(a.seed, a.base_world, a.map, json.loads(a.overrides.read_text()) if a.overrides else None)
    except WorldgenError as e:
        print(f"worldgen: {e}", file=sys.stderr)
        return 2
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "world.sdf").write_text(sdf)
    (a.out / "scenario.json").write_text(json.dumps(sc, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
