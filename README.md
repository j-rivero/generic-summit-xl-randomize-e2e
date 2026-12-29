# Randomized end-to-end navigation tests for the Summit XL

End-to-end navigation tests in simulation, each in a world that a seed
generates. The [INSAION agent](https://docs.insaion.com/agent/ci-simulation)
can record every run, so that a failed one can be opened and understood
afterwards.

A Robotnik Summit XL running [EasyNav](https://github.com/EasyNavigation)
drives to a goal through a warehouse in Gazebo Jetty (ROS 2 Lyrical). A seed
decides the start, the goal and the clutter on the floor. The test passes when
the robot reaches the goal in time without touching anything, and ends with a
normal exit code. Everything runs on CPUs: the lidar is ray cast by the physics
engine, and the one small camera is rendered in software.

## Run it

It needs Docker, and `python3` on the host for the summary.

```bash
docker build --target base -t summit-xl-e2e-sim:local .
./run_job.sh --seed 7 --scenario e2e/scenarios/local_props.json   # one random world
./run_job.sh --scenario e2e/scenarios/pinned_red.json             # a world the robot fails in
./run_job.sh --seed 7 --scenario e2e/scenarios/clear.json         # a route with nothing on the floor
```

That image holds the released packages only, and the props are models the
warehouse already installs, with boxes and cylinders of random size. The full
image adds a layer with props from Gazebo Fuel, and then a seed needs no
scenario file:

```bash
docker build -t summit-xl-e2e-sim:local .
./run_job.sh --seed 7
./run_job.sh --scenario e2e/scenarios/pinned_collision.json       # a world where the robot hits a toolbox
```

The props of `e2e/worldgen.py`, with sizes measured from their collision shapes:

| Where from | Props |
| --- | --- |
| Gazebo Fuel, full image only | Cone, barrel, toolbox, backpack, fire extinguisher, trash can, cardboard box, euro pallet (0.14 m tall), office chair, table, standing person |
| Made by the generator | `Box`, 0.3 to 1.2 m long, 0.3 to 0.8 m wide, 0.15 to 1.5 m tall; `Cylinder`, 0.08 to 0.35 m in radius, 0.3 to 1.5 m tall. Each one gets a size of its own, which `scenario.json` keeps |
| The warehouse, with `local_props.json` only | Bucket, pallet jack, two loaded pallets |

The build needs Gazebo Fuel to answer; a run does not, and
works with no network.

`run_job.sh` prints a summary and leaves the run in `out/<time>-<name>/`:

| File | What it is |
| --- | --- |
| `scenario.json` | The seed and everything it decided: start, goal, props, lidar noise, time limit |
| `world.sdf` | The generated world. `gz sim world.sdf` shows the scene where the warehouse's models are installed, as in the image |
| `result.json` | Verdict, reason, times in UTC, simulation time, speed, where the robot ended |
| `launch.log` | Output of Gazebo, the robot and EasyNav |
| `job.log` | Output of the job |

`--scenario out/<run>/scenario.json` runs the world of an earlier run again.
A seed gives the same world only with the same image.

| Exit code | Meaning |
| --- | --- |
| 0 | Passed |
| 1 | Failed: `timeout` or `collision` |
| 2 | The harness had a problem and nothing was judged: `not_ready`, `stack_died`, `wall_timeout`, `worldgen`, a wrong argument, another job running, a container of an earlier job still there, credentials that could not be read, an agent that did not start, a simulation container that ended in any other way |
| 4 | The device token was found in the job log, which is then deleted |
| 130 | Interrupted with Ctrl-C |

Time limits are in simulation time, so a slow machine does not fail a test.
Both containers are pinned to four CPUs (`CPUSET=0-3`), which is what a GitHub
hosted runner has. One job runs at a time; a second one is refused. Ctrl-C
stops the test and then the agent, as after any run.

Measured on four CPUs of a desktop machine: once the robot moves, the
simulation runs at 0.62 to 0.65 of real time (the summary prints the average
of the whole run, start included: 0.47 to 0.59). A passing run takes 14 to
31 s of simulation (35 to 60 s of wall-clock time) for 6 to 13 m; a run that
times out takes its whole limit (60 s plus 8 s per metre of route), 3 to
6 minutes. The image is 5.9 GB; the Fuel props are 20 MB of it.

## Film a run

```bash
CPUSET= ./run_job.sh --seed 1 --scenario e2e/scenarios/local_props.json --film
```

`--film` adds two cameras with Gazebo's video recorder. When the test ends,
the run's folder holds two more files:

| File | What it shows |
| --- | --- |
| `film_overview.mp4` | The warehouse from above, 5 frames per second. Everything above 6 m is cut off, so the lamps do not hide the floor |
| `film_chase.mp4` | The robot from behind and above, 10 frames per second |

The start has a green disc on the floor and the goal a red one as wide as the
goal tolerance. Each has a ball of its colour high above it, because the floor
of a rack bay cannot be seen from above. Cameras and marks have no collision,
so the robot and its lidar meet the same world as without `--film`.

The videos run in simulation time. They are still rendered in software, so a
filmed run is slow: on eight CPUs it ran at 0.05 to 0.07 of real time (14.5 s
of simulation in 3 min 47 s), and a filmed test gets ten times the usual
wall-clock limit.

Do not take the verdict of a filmed run for the test's. One world passed in
24.0 s without `--film` and stalled at its start in its one filmed run;
another passed both ways.

## On GitHub

`.github/workflows/e2e.yml` runs on every push to `main` and by hand (Actions,
e2e, Run workflow). After the checks that need no simulation, it runs one job
per world on GitHub's hosted runners:

- Three seeds drawn from the number of the workflow run, with the props of
  `local_props.json`, so that these jobs do not depend on Fuel. A re-run repeats them,
  and a manual start can name its own seeds.
- `pinned_collision.json`, the world where the robot hits a toolbox (see
  below). A failure of this job does not fail the workflow. It is the one job
  that builds the image with the Fuel props; when Fuel is down, it fails at
  that step.

Each job writes the run's summary on the page of the workflow run and keeps
its `out/` folder as an artifact with the job's name. Every job builds the
simulation image first. When the repository holds an INSAION device's
credentials, every job is recorded too (see below).

## Record the runs with INSAION

One INSAION device records one run at a time, and two agents with the same
credentials disconnect each other: register one device for each machine that
runs the tests, such as one for your desk and one for GitHub.

1. In INSAION: Devices, Add Device, Docker. Copy the enrollment key out of
   the command it shows, and start the agent with a folder of your own as its
   state folder:

   ```bash
   mkdir -p -m 700 ~/.config/insaion-ci
   read -rsp 'Enrollment key: ' ENROLLMENT_KEY && export ENROLLMENT_KEY
   docker run -d --name insaion-agent --network host --pid host \
     -v /proc:/host/proc:ro -v /sys:/host/sys:ro -v /etc:/host/etc:ro \
     -v ~/.config/insaion-ci:/var/lib/insaion-agent \
     -e ENROLLMENT_KEY ghcr.io/insaion/agent:v1.5.1-lyrical
   ```

   When the Add Device page shows the device online, remove the container
   and take the folder, which belongs to root, for yourself:

   ```bash
   docker rm -f insaion-agent
   unset ENROLLMENT_KEY
   docker run --rm -v ~/.config/insaion-ci:/d --entrypoint chown \
     ghcr.io/insaion/agent:v1.5.1-lyrical -R "$(id -u):$(id -g)" /d
   ```

   It now holds `device_id.txt` and `device_token.txt`. The token is a
   secret: whoever has it can send data as the device.
2. Give the folder to the job:

   ```bash
   INSAION_CREDS_DIR=~/.config/insaion-ci ./run_job.sh --seed 7
   ```

   The job copies the two files into a folder in memory for the agent and
   deletes the copy when it ends. If the agent replaced the token during the
   run, the job says so and saves the new one in your folder. Without the
   variable the test runs with no agent.

   The two values can also come from [pass](https://www.passwordstore.org/),
   and then never reach a disk: set `INSAION_PASS_ID` and
   `INSAION_PASS_TOKEN` to the names of the two entries instead. A token
   that the agent replaces is lost that way, so never use "Rotate
   credentials" on such a device.
3. After the first run, in the device's Config tab under Data Collection,
   tick Record for the topics below, and under Rolling buffer settings,
   Uploads, switch on "Automatic upload when a recording ends".

On GitHub the two values are repository secrets (Settings, Secrets and
variables, Actions), `INSAION_DEVICE_ID` and `INSAION_DEVICE_TOKEN`:

```bash
gh secret set INSAION_DEVICE_ID < ~/.config/insaion-ci/device_id.txt
gh secret set INSAION_DEVICE_TOKEN < ~/.config/insaion-ci/device_token.txt
```

With them the workflow records every job, and runs the jobs one after the
other instead of side by side. Without them, as in a fork, it runs as before
and records nothing. A token that the agent replaces during a job on GitHub
is lost with the runner: the next job is then refused, and the device has to
be registered again.

Only a run that did not pass is uploaded. The device uploads whenever a
recording ends, so the job decides: after a failure, a harness problem or an
interruption it stops the agent, which ends the recording and uploads it; after
a pass it kills the agent, and the recording is dropped with the container.
INSAION may still list a dropped recording, with nothing in the cloud. Runs are
found in INSAION by time: the summary prints the start and the end in UTC.

| Topic | What it shows |
| --- | --- |
| `/e2e/scenario` | The content of `scenario.json` |
| `/e2e/result` | `running`, then `passed`, `failed: <reason>` or `error: <reason>` |
| `/e2e/contact` | The model the robot touched |
| `/front_camera/image/compressed` | What was in front of the robot |
| `/front_laser/points` | What the lidar saw |
| `/ground_truth` | Where the robot really was |
| `/tf`, `/tf_static` | Where EasyNav believed it was (`map` to `base_footprint`) |
| `/robotnik_base_control/odom`, `/cmd_vel`, `/imu/data` | Wheel odometry, velocity command, IMU |
| `/diagnostics`, `/rosout` | EasyNav's diagnostics and logs |

## How it is put together

| File | What it does |
| --- | --- |
| `Dockerfile` | Released packages only, plus the props from Gazebo Fuel so that a run never downloads anything |
| `run_job.sh` | The whole job: agent, test, upload, summary |
| `e2e/worldgen.py` | Seed and overrides in, `world.sdf` and `scenario.json` out. It rejects worlds with no path wide enough for the robot |
| `e2e/run_scenario.py` | Starts the stack, sends the goal, judges from the true pose and the contacts |
| `e2e/e2e.launch.yaml`, `e2e/summit_e2e.urdf.xacro`, `e2e/bridge.yaml` | Gazebo headless, the robot with its sensors, the bridges, EasyNav |
| `e2e/easynav.params.yaml` | EasyNav's warehouse configuration without the sensors this robot does not carry |
| `e2e/scenarios/clear.json` | No props: the route alone |
| `e2e/scenarios/local_props.json` | Props from the warehouse's own models, for an image built without Fuel |
| `e2e/scenarios/on_route.json` | A random world with one prop on the way: the robot has to go round it |
| `e2e/scenarios/pinned_red.json` | A fixed world the robot fails in most of the time (see below) |
| `e2e/scenarios/pinned_collision.json` | A fixed world where the robot hits a prop (see below); it needs the Fuel props |
| `.github/workflows/e2e.yml`, `e2e/ci_runs.py` | The same job on GitHub's runners, and the worlds each workflow run gets |
| `e2e/test_e2e.py` | Checks of the generator, the judge and the job script; no ROS and no Docker needed: `python3 -m unittest discover -s e2e -p 'test_*.py'` |

A scenario file fixes any of `start`, `goal`, `props`, `n_props`,
`prop_models`, `route_props`, `lidar_noise` and `planner_voxel_m`; the seed decides the rest.
A key it does not know is an error.

A world the seed has a part in keeps room. Its start, its goal and the way
between them are 1 m or more from everything the map shows, and every prop
stands 1 m or more off that way. The reason is in EasyNav's configuration: it
stops the robot when something is nearer than 0.8 m, and it steers round a
prop, which no map shows, at 0.7 m. With less room a run tests that reflex
more than the navigation: 4 random worlds of 10 timed out that way, and with
the rule 12 of 12 passed.

No prop is put on the way unless the file asks for it with `route_props`;
about every second such world timed out. A file that gives `start`, `goal`
and `props` is taken as it is, as long as the robot (0.7 m) fits. That is how
the two pinned worlds are kept, and how the `scenario.json` of any run
replays it.

The robot, the warehouse and the navigation configuration come from
`easynav_playground_summit` (Robotnik's Summit XL model, the AWS RoboMaker
small warehouse world). The props are PBR models from Gazebo Fuel.

## What the robot sees, and the run that fails

The lidar is ray cast against collision shapes, not against what is drawn.
Three things follow from that, each found by a run that failed:

- The big rack on the left wall has one solid block as collision, while the
  map shows open floor between its uprights. The generated world gives that
  rack its visual mesh as collision, so the lidar, the map and the camera
  agree. Without this the robot stopped in front of a wall no image showed.
- The lidar's minimum range is 0.55 m. With the original 0.2 m its lowest
  rings hit the top of the robot's own collision box, and EasyNav would not
  move.
- The lidar has 180 samples per ring instead of 360, to keep the simulation
  above half of real time on four CPUs.

EasyNav's planner keeps one lidar point per voxel before it looks at heights.
With its default voxel, 0.3 m, the point kept of a low object is often one near
the floor, and the planner sees no obstacle. The tests use 0.1 m
(`downsample_resolution` in `e2e/easynav.params.yaml`). `pinned_collision.json`
asks for the default back with `planner_voxel_m`, and puts a toolbox 0.299 m
tall on the route: the path goes through it, the robot drives into it about
10 s after the start, and the run ends with `failed: collision`. Nothing brakes
the robot either, because its reflexes ignore everything lower than 0.3 m
(`z_min_filter`). Lowering that to 0.1 m alone made it brake and still hit the
toolbox; with the 0.1 m voxel it goes round.

`pinned_red.json` is a world from before random worlds kept 1 m of room: the
goal is in a bay of the rack. The way in passes a rack upright at 0.78 m,
EasyNav calls 0.8 m too close, stops, backs off, tries again, and the run
ends with `failed: timeout` 3.3 m from the goal. The margin is 2 cm, and it
shows: the world failed four times out of four on a desktop machine, and on
GitHub's runners it failed once and passed once.

## Licence

Apache-2.0, see `LICENSE`.
