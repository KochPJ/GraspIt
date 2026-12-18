## Overview

<img src="images/grasp_clone.png" width="330"/> <img src="images/grasp_cup.png" width="330"/> <img src="images/grasp_bottle.png" width="330"/>

## Installation
The robot simulation currently runs on Isaac-Sim 2023.1.0-hotfix.1. While this is no longer a release version of Isaac-Sim, docker deployment is still possible. Docker installation of Isaac-Sim requires the [NVIDIA Docker Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).

````
git clone https://github.com/KochPJ/GraspIt.git
docker pull nvcr.io/nvidia/isaac-sim:2023.1.0-hotfix.1

cd GraspIt/GraspIt_web/graspsim/docker
./build_docker.sh
````

## Usage

### Browser mode (livestream)

`--livestream webrtc` streams the simulation instead of opening a window (always headless), with
the settings of Isaac Sim's `standalone_examples/api/omni.isaac.kit/livestream.py`:

````
omni_python graspsim.py -i "0" -r robot_configs/config.toml --livestream webrtc
````

Then open `http://<host>:8211/streaming/webrtc-client/` in Chrome and press ▷.
`--livestream native` is for the Omniverse Streaming Client instead.

In GraspIt_web the web page starts graspsim this way (`api/`, `../docker-compose.yml`).

### Rendering

`--render_every N` renders a frame every N physics steps. The frames are only there to watch:
everything a test decides on runs in the physics callback (`viewer.physics_step`), the contacts
come from physics views and PhysX moves the stage's poses (the slip) in every physics step, with or
without a frame. Rendering, though, takes about as long as the physics (22–48 ms a step for 10–50
environments on an RTX 3060). Left empty, graspsim renders every step while someone watches - with
`--livestream` or a window (`--no-headless`) - and every 10th (`RENDER_EVERY` in `constants.py`)
otherwise. Measured with the UR5e on scenes_test/scene_0 (200 grasps), grasps a minute:

| environments | every step | every 10th |
|---|---|---|
| 10 | 32 | 68 |
| 25 | 46 | 76 |
| 50 | 52 | 79 |

with stage and slip of every grasp the same to the last digit. Beyond about 25 environments the
physics on the CPU (PhysX, `gpu_dynamics` off) and graspsim's Python per environment are what
takes the time. The warm-up frames at each scene's start (`reset_and_warmup`) are always rendered.

After every physics step PhysX writes each body's pose into the stage - the slip is measured from
those (`observer.py`) - and, as Isaac Sim's app sets it, its velocities too. graspsim never reads
those, so `create_simulation_app` turns that off (`/physics/updateVelocitiesToUsd`): measured as
above with every 10th step rendered, 77 / 89 / 94 grasps a minute for 10 / 25 / 50 environments
instead of 68 / 76 / 79, every grasp the same to the last digit. Tried and left: PhysX on the GPU
(GPU dynamics with the CPU pipeline) was slower here - 49 / 65 / 72 - and grasped otherwise (more
grasps lost, more slip); more PhysX CPU threads (`/persistent/physics/numThreads` 16 instead of 8)
changed nothing.

The observer (`observer.py`) reads what it needs of all environments at once each step - their
joints through one view of all arms, the fingers' contacts once, the stage's poses through one
transform cache - and moves the TCP markers (`/World/tcp`) only in steps that are rendered, in one
change of the stage: written for every environment in every step, the markers alone had taken two
thirds of its time, their change notices to the viewport and stage windows more besides. Measured
as above: 127 / 124 grasps a minute for 50 / 25 environments instead of 91 / 88 (a step at 50
environments 60 ms instead of 83, the observer's share 2.5 ms instead of 23), every grasp the same
to the last digit.

### Light rig

`--light_rig` (default `Default`) sets the lighting as the viewport's lighting menu does it (Light
Rigs: Default, Grey Studio, Colored Lights), once the ground plane is there (`light_rig.py`); `stage`
leaves the stage's own light, the sphere light of Isaac Sim's ground plane. Kit itself never applies
its default rig here: it skips anonymous stages (`defaultRigIgnorePattern "^anon:"`), and
SimulationApp's are. A rig chosen in the livestream's menu holds until the run ends. The demo
recorder takes its choices from the same `light_rig.py` and sets the rig for each scene's new stage.

### GPU

`--gpu N` (default: `GRASPSIM_GPU`, else 0) runs everything on GPU N, as `nvidia-smi` counts the
GPUs: Isaac Sim's renderer (`active_gpu`, `multi_gpu` off) and its physics (`physics_gpu`), and
cuRobo (`torch.cuda.set_device`; `controller.py` and `scene.py` put its tensors on torch's current
GPU). CUDA counts them by PCI bus as well (`CUDA_DEVICE_ORDER=PCI_BUS_ID`). Kit's GPU table at the
start of a run says which one it renders on ("Active: Yes"). In GraspIt_web graspsim's container
has all of the host's GPUs; the page shows them under „GPU“, a choice with more than one (`api/`: the
container's GPUs from `nvidia-smi`, a GPU it does not have is refused before the start). `gpu.py`
holds both - the listing and SimulationApp's config - for the demo recorder's `--gpu` as well.

### Setups (with GraspIt_web's demo recorder)

`--setup <name>` plans and tests every scene for a setup saved from the demo recorder's page
(`../setups/<name>.json`, `/setups` in the container): the robot, which way it looks, where it
stands on the table top and its start joints (`setups.py`, `placement.py`). The robot then stands
upright on the table as in the demo, one base for all objects, and its joint trajectories fit the
demo recorder. The output goes into `setups/<name>/` next to each `scene.yaml` - `trajectorys.json`,
`dataset.json` and `setup.json` (which setup, where base and table top were); scenes with output
for exactly this setup are skipped. `--plan_only` only plans and saves the trajectories.
There is one `setup.json` per directory, and it vouches for every file in it. So before a run
writes output for a changed setup (or another start variance), whatever is there for the earlier
version moves into `setups/<name>/earlier/<when its setup.json was written>/` together with that
`setup.json` (`setups.set_aside_earlier`). Stopped runs' `.partial/` directories made for the
current version stay. Otherwise the earlier output would count for the new version as soon as the
new `setup.json` is there. The demo recorder, for one, prefers a full run's output to a
`_maxN` run's.

````
omni_python graspsim.py -sp /share/scenes --setup ur5e_ecke [--plan_only]
````

Without `--setup` nothing changes: the Franka tilted by 90 degrees, moved to each object.

The demo recorder records demonstrations of the best of these grasps (`../demo_recorder`): it reads
the output with `grasp_results.py` - which trajectories a dataset tested, how far each grasp got
(the tests of its test set), how much it slipped and how each trajectory moves the arm (of a grasp
and its 180° turned copy it records only the one with the shorter way, and none that turns the
arm round) - and goes through the scenes in graspsim's order
(`scene_list.py`, which `utils.get_scene_paths` uses too). Both are standard library only, so
GraspIt_web's pages list the scenes of a scene directory with them, each with what graspsim left
for it (`scene_done` in `graspsim.py` says whether a run with the page's options would skip it).

While it runs, graspsim reports to GraspIt_web's page what it is doing: the scene and its objects,
the trajectory search per object (grasp poses planned, trajectories found), the grasp test per
object (trajectories tested, how far they got) and each environment's state - as
`GRASPSIM_STATUS {json}` lines (`run_status.py`), only with `GRASPSIM_STATUS=1` in the environment,
which the API sets. On a console it no longer prints the environments' states every frame.

The UR5e is the demo recorder's: UR5e + Robotiq Hand-E without extra parts, its fingers closing
along tool0's y, the TCP 0.145 m beyond tool0 (`RobotSpec.tcp_offset`; cuRobo plans `wrist_3_link`
to the grasp pose moved back by it) and graspsim's own cuRobo config with the Hand-E's collision
spheres (`robot_configs/curobo/ur5e.yml`). The Hand-E is Isaac Sim's asset (the 6.0 asset pack's
`Isaac/Robots/Robotiq/Hand-E/`, without its `.thumbs/`) in graspsim's own `assets/robotiq_hand_e/`
(`robot.py: HAND_E_USD`), so no Nucleus server is needed; the arm and the Franka come from Isaac's
assets, from `OMNI_SERVER` where it is set (`assets_root.py`).

A UR5e setup can mount the Hand-E turned 90° about its approach axis (`"finger_axis": "x"`, on the
page **Robot Config → Greifer**): its fingers then close along tool0's x. The grasp poses stay
as sampled, fingers along their y - only the TCP turns with the gripper (`RobotSpec.tcp_yaw`,
`with_gripper_yaw`): cuRobo plans `wrist_3_link` to the grasp pose turned back by 90° about its z,
the Hand-E's spheres (those of `wrist_3_link` in the config, which stays as it is) are turned with
it when the config is loaded, and the TCP of the recorded grasp poses, of the slip axes, of the
tests and of the start variance is the turned one - its y still the closing direction. Outwardly a
grasp is the same: same grasp point, approach and finger line, only the wrist is turned 90°
further. The setup records it (`setups.py`; left out of the file for y, so outputs from before
still count), so changing it plans the setup's scenes anew. The demo recorder mounts the Hand-E
alike and records its TCP turned alike (`tcp_yaw` in each episode's meta).

A UR5e setup can also lengthen the Hand-E's fingers (`"finger_extension": 20`, in mm, -20 to 100;
**Robot Config → Greifer → Fingerverlängerung**) - a gripper variant (`fingers.py`). What of the
fingers sticks out of the housing (beyond 0.10475 m along tool0's z, 47 mm) is stretched along the
approach so that the tips move out by the extension, with one mapping for everything: the finger
meshes and their colliders in Isaac Sim (`robot.py: stretch_finger_prims`, scale ops in front of
each finger prim's own transform - the instancing stays), the TCP between the pads
(`RobotSpec.with_fingers`: 0.1621 m for +20 mm), the finger spheres of `wrist_3_link` when the
config is loaded (`controller.py: _stretch_finger_spheres`; from about +30 mm each becomes several,
so that their rows keep their spacing, and the fingertip stays covered). The grasps are the
variant's own where the sampler made them (`grasps_hand_e_finger20mm.hdf5`), else the Hand-E's
(`grasp_files.for_setup`); the setup records the extension, so changing it plans its scenes anew.
The demo recorder builds the same gripper and records `finger_extension` in each episode's meta.

A setup can name the cameras on the robot's hand (`"camera": "realsense_1280x720.json"`, several -
up to four - as `"cameras": [...]`, **Robot Config → Kameras an der Hand**): files in the demo
recorder's `cameras/`, each with its `hand_eye` and its `collision` (housing, holder, margin).
`camera_mount.py` turns those numbers into collision spheres on a link of their own, fixed to the
flange: each housing covered without gaps, and a row from it to the gripper's nearest sphere. One
camera stays `"camera"` in the file and in `to_dict`, as before there could be several: output made
for such a setup still counts for it. cuRobo then plans around them as around the gripper - also around
the object to be grasped, so grasps that would run the camera into something find no trajectory.
Nothing about them is written by hand: move the camera in its file and the spheres follow. The
camera's numbers count as part of the setup (`to_dict`), so another camera or calibration means
another setup and its scenes are planned anew, even with `--retest`. Setups without a camera are
what they were. In the container the files are mounted at `/demo_recorder/cameras`; a run prints
`cuRobo: Kamera ... auf camera_mount: N Kugeln` (`Kameras a, b ...` for several). Only the way to the grasp is planned around the
camera: the tests after closing and the demo's lift check nothing.

A setup can make the last centimetres straight (`"approach": 0.05`, in m, **Robot Config →
Anfahrt**), in one of two ways (`"approach_mode"`); without it (0, **Direkt**) cuRobo plans straight
to the grasp pose and the last centimetres come in as they come - in the demos of 2026-11-09 a
median 28° off the approach axis and 23 mm sideways over the last 5 cm. Either way, ways in more
than 5 mm off the axis or turning by more than 3° are dropped.

- **Zwei Bahnen** (`"two_plans"`, the default): each grasp is planned to its pre-grasp - the grasp
  pose moved back that far along its approach axis - and from there in, cuRobo holding the
  orientation and the position across the axis (`PoseCostMetric` hold). The way in is planned on a
  MotionGen of its own (`_approach_motion_gen`): in cuRobo 0.7.6 a held plan leaves its MotionGen
  worse at the free plans after it (on the same one the pre-grasps found dropped from about 90 % to
  45 %), at the cost of a second planner on the GPU. A slim one (`APPROACH_IK_SEEDS`: 8 IK seeds,
  no finetuning, a warmup of its own without it - cuRobo's always finetunes): half the first one's
  memory (batch 60: 1.9 against 3.5 GB), as many ways in found (the same 900 poses: 449 against 443
  grasps), the way in as fast. Larger batches cost a few grasps (the same 960 poses: batch 60 474,
  120 450, 160 445 - lost in single batches whose ways in turned off the axis) in less planning
  time per grasp. With it a
  5 cm approach finds as many grasps as planning straight to them (on `scenes_test/scene_0` 89.9 %
  against 89.8 %, each grasp and its turned copy counted once), in twice the planning time; 10 cm
  finds 77.7 %. Both plans run from rest to rest: the arm stops at the pre-grasp (about 0.5 s), and
  cuRobo times the short way in slowly (5 cm in about 1.3 s as played, 4 cm/s). `"approach_speed"`
  (m/s, **Tempo hinein**) retimes it (`_retimed`): the same way, its joints by the distance along
  it in joint space, with a smooth timing of its own from rest to rest (a quintic, no jump in
  velocity or acceleration at either end - cuRobo's own ends with an abrupt stop at the grasp), to
  that mean TCP speed as graspsim and the demo recorder play it (one waypoint per physics step),
  slower where cuRobo's velocity or acceleration limits of a joint would be exceeded, and in
  cuRobo's own timing where that is no faster; the run prints how many. For 5 cm the joints'
  accelerations bind at about 10 cm/s (60 ways in: asked for 10, 9.7 cm/s in the median; for 15,
  11.2).
- **Griffanfahrt** (`"one_plan"`): one plan with cuRobo's grasp approach metric
  (`PoseCostMetric.create_grasp_approach_metric`), which holds orientation and axis over the plan's
  last 40 % of steps (`ONE_PLAN_TSTEP_FRACTION`) - through the pre-grasp without stopping, the way in
  at the plan's own speed, one MotionGen. The hold being a cost, fewer ways in pass the check: on
  `scenes_test/scene_0` at 5 cm 54 % of the grasps (two plans 88 %, the same subset), most of the
  rest turning 3-10°; 0.5 or 0.7 of the steps found 21 % and 25 %, 7 cm 31 %. The metric in a
  MotionGen's very first plan found nothing at all; graspsim's warmup plans before it.

Turning grasps 180° about their approach axis where only the turned one is reachable (with a hand
camera often only one of the two is) needs no option: the sampler already stores every grasp both
ways (poses 2k and 2k+1). A setup option that planned the reachable turn for both was tried on
2026-11-10 and dropped - 1-2 % more grasps (6 % with 10 cm), each counted once, for twice the
trajectories to test.

cuRobo's settings (`motion_gen_settings.py`): in graspsim's batched planning cuRobo 0.7.6 takes one
trajectory optimisation and one graph seed per grasp whenever the graph planner may run, and never
reads `num_batch_ik_seeds`, `num_batch_trajopt_seeds` or the graph seed counts - those are no
options any more. A batch is tried until all its grasps are found or `plan_timeout` runs out, so
with one unreachable grasp in it every batch takes the timeout: 5 s by default (10 s found 1 % more
in twice the time).

GPU memory (`gpu_memory.py`): cuRobo lays its buffers out for the batch (`--controller_batch_size`)
when it warms up, each MotionGen its own - about 62 MB per grasp of the batch (UR5e, Hand-E with
camera: 3.6 GB at 60, 12.3 GB at 200), trajectory optimisation 45 %, its finetuning 25 %, IK 23 %;
Isaac Sim takes about 2.4 GB besides. With two plans the slim MotionGen of the way in plans beside
(`gpu_memory.WAY_IN`, about 55 % of a full one; batch 160 fits a 24 GB GPU beside Xorg). Before warming up a run prints its estimate
(`cuRobo: Batch ...`), after each MotionGen's warmup what it took (`cuRobo: Planer ...`), and a
`WARNUNG` with the largest batch that would fit; where the GPU runs out - at the warmup, or the
first MotionGen's warmup leaves too little for the second - the run stops with a
`GpuMemoryError` saying so, exit code 1, instead of Kit logging the CUDA error every physics step.
An error in planning stops the run the same way.

The Hand-E's sliders: 0 is open (50 mm between the fingertips, as the start joints and the
collision spheres have it), closing goes to -0.025 (below the USD's own lower limit of 0, hence
`finger_limit_overrides`). Its fingers are driven like the Franka's (acceleration drive, stiffness
6000, damping 1000, at most 40 N): with `pl/pl.py`'s force drive (100 N) the fingers knocked the
20 g scene objects away or pushed through them - the objects take at most 1 N·s of contact impulse
per step (`geometry.py`), at 1/60 s that is 60 N.

The arm's joint limits: Lula plans the lift and the shaking (`controller.py`) within those of its
URDF, the physics holds the arm within those of the USD. graspsim widens both to ±2π (±360°) for
both robots - `RobotSpec.joint_limit_overrides` and its own URDFs in `robot_configs/lula/` - so that
Lula finds a lift more often: the Franka's own limits are far narrower (joint 4 only -176° to -4°),
the UR5e has ±2π already except at its elbow (±π). cuRobo plans the approach within the robot's own
limits (its URDFs are cuRobo's). The demo recorder keeps the robot's own limits throughout: Isaac
Sim's Lula files and the USD's limits (`demo_recorder/robot_specs.py`).

The pendulum test swings one joint between two turning points at a constant speed - in the
standard set the Franka's joint 6 at π/2 rad/s between fixed ones, the UR5e's wrist_1 by π around
where it is - moved into the joint's own range, 0.1 rad inside (`PENDULUM_LIMIT_MARGIN`): the joint
never gets beyond it, and with a turning point outside (the UR5e's wrist at -4.9 rad: -6.44, beyond
-2π) the test swung for ever. A pendulum test not done after 10 s (`MAX_PENDULUM_TIME`, or 1.5 times
as long as its swings should take) fails, as if the grasp had been lost in it.

The grasp test plays a trajectory one waypoint per physics step (1/60 s), and cuRobo's waypoints
are `interpolation_dt` (0.01 s) apart: the arm takes 1.67 times as long as planned. Each waypoint
goes to the drives with the velocity its positions move at then (`SimViewer._played_action`), not
cuRobo's, which is 1.67 times that: the drives' damping pulls towards the velocity target, and with
cuRobo's the arm ran up to 8° ahead of its positions and at the end swung back past the grasp pose
by up to 16 mm - the UR5e and the Franka alike, the Franka's armature on joint 1 did not change it.

### Test sets: the tests after closing

After closing, each grasp goes through the tests of a test set (`--tests`, `test_sets.py`), one
after the other; where it loses the object it stops, and its stage is how many tests it passed.
The built-in `standard` set is the tests graspsim always had: lift (0.2 m up, then 0.2 m along the
world's +x), linear (±0.2 m along the world's y) and pendulum. Any other set is a file in
`../test_sets/<name>.json` (`/test_sets` in the container), made on GraspIt_web's page (the test
editor with its 3D preview and trial run):

| Test | What it does |
|---|---|
| `lift` | always the first: the TCP up by `height`, then `shift_distance` along `shift_direction` - with the table and the other objects still there; after it they are taken away |
| `linear` | along `direction` to +`amplitude`, then `cycles` times to -`amplitude` and back |
| `pendulum` | one joint (per robot) swings `amplitude` degrees around `center` (or where it is) at `speed` deg/s, `periods` times |
| `hold` | still for `duration` seconds |
| `rotate` | the gripper turned about an axis of the TCP (z: approach, y: along the fingers, x: across) to ±`angle`, a sine at `frequency`, `cycles` times |
| `shake` | along `direction` a sine of ±`amplitude` at `frequency`, `cycles` times |

Directions are `+x` ... `-z` in the `world` frame (the table's axes) or the `robot` frame: +x
horizontally from the robot's base towards the grasp, +y left of that, +z up - meant alike for
every setup (`-x` with a lift's shift brings the object towards the robot, where the UR5e still
reaches it). Lift and linear are Lula's time-optimal trajectories through waypoints 2 cm apart,
slowed down by `speed` (1: as before); rotate and shake follow their sine exactly, Lula's IK for
every physics step (`grasp_tests.py`, `controller.pose_trajectory`), faded in and out over half a
period. The pendulum's joint and centre are per robot, so one set serves the Franka and the UR5e.

Each set keeps its own results: the standard's in `dataset.json` as before, any other's in
`dataset.<name>.json`, with the set it was made with beside it (`dataset.<name>.tests.json`). A
scene counts as done only for exactly that set - a set edited since is tested anew. The dataset
says its tests (`"tests"`), and the slip has a slot per test. The trajectories are the same for
every set: a run with another set loads the planned ones.

The slip is how far the object slid and turned in the gripper, along and about the TCP's axes,
per axis the furthest either way: in closing's slot since it began to close, in the tests' since
the lift began - what closing did (the fingers pushing or turning the object into place) is not
counted again in every test; the dataset says so (`"slip_from": "lift"`). It is the slide of its
point that was at the TCP then - not of its origin, which a turn alone moves by its distance from
the grasp - from its pose against the hand link's (`RobotSpec.hand_link`), both as the stage has
them, so of the same physics step (`observer.py`). Grasps are ranked by the tests' slip; closing's
is beside it (the pendant export's `closing_slip_mm`/`_deg`). Datasets made before 2026-12-03
measured every slot since closing began, closing included in every test's: one grasp of
scenes_test/scene_2 in 14 got its ranked slip from closing alone (a screw turning 31° into the
fingers, then holding). Added up, closing's and the tests' are at most what one measure from
closing on gives (`Grasp.slip_with_closing`; the demo recorder ranks by that).
Datasets made before 2026-10-22 measured TCP and object apart in the world, the object's pose a
physics step behind the TCP's, and kept only the largest positive value per axis: their position
slip is mostly the test's speed (19 mm lifting at 1.1 m/s) and the turn of the hand, 30-50 mm
where the gripper's measure has 2-3. A scene done already keeps them until it is tested again:
`--retest` (on the page: **Fertige Szenen neu testen**) tests the scenes done already with their
planned trajectories, `--rerun` (**Fertige Szenen neu planen**) plans them anew as well.
cuRobo is warmed up (its CUDA graphs captured for `--controller_batch_size`) before it first
plans, not at the start: a run that only tests loaded trajectories never warms it up, whatever
the batch size - at batch 100 the Franka's warmup beside the livestream ran out of GPU memory.

`--trial` (the editor's trial run) writes nothing: no dataset, no trajectories - it loads what was
planned for the scene (any `trajectorys*.json`, `--max_trajectories` of it picked at random, the same
ones in every trial of the scene), else plans without saving; where what was planned has nothing for its objects, it plans them. With `--objects 2` (or
`1,3`) only those objects are planned and tested. The API refuses a trial of an object without
grasp poses in its robot's grasps file (`POST /api/trial_objects` lists each object's poses and the
trajectories a trial would test), and a trial that tested nothing ends failed, saying so.

````
omni_python graspsim.py -sp /share/scenes --setup ur5e_ecke --tests kurz
````

### Grasp files: the Franka's and the Hand-E's

The grasp sampler writes one file per gripper beside each scene.yaml (`--gripper`): `grasps.hdf5`
for the Franka Hand (the one the scene.yaml's `grasp_path` names) and `grasps_hand_e.hdf5` for the
Robotiq Hand-E. A UR5e run takes `grasps_hand_e.hdf5` where a scene has it, otherwise
`grasps.hdf5` as before; a Franka run always `grasps.hdf5` (`grasp_files.py`). Both have the same
pose format - the grasp point between the fingers, z the approach, the fingers closing along y -
which graspsim takes as the TCP pose (the UR5e's 0.145 m beyond tool0, the Franka's
`right_gripper`).

The file a run used is recorded as `grasps`, the first key of `trajectorys*.json` and
`dataset*.json` (missing: `grasps.hdf5`; `setup.json` has the last run's), and each output file is
checked for itself - a `setups/<name>/` holds several runs' files. Output made from another file
than the robot takes now does not count: its trajectories are planned anew, the scene is not done
(`scene_done`), and `grasp_results.find` - the pages, the demo recorder - passes it over as made
from other grasps. A file sampled anew under the same name is not noticed: `--rerun` (on the page:
**Fertige Szenen neu planen**) runs the scenes done already as well, each planned anew instead of
taking its trajectories, and replaces their trajectories and results - `--indices` picks which.

### Start variance

So that demonstrations do not all start alike, each trajectory starts from start joints of its own
near the robot's start joints (the setup's home, else its default joints): their TCP moved by a
random offset, uniform within ±`--start_variance_xy` along x and y and ±`--start_variance_z` along
z of the world, and turned by up to ±`--start_variance_rot` degrees about each of its axes (default
0.05 m, 0.03 m, 10°). cuRobo's IK finds the joints, starting from the start joints and run as
`plan_batch` runs it (`controller._sample_starts`): collision free, the arm in the same
configuration (no joint more than 1 rad away), drawn again where it fails. All three 0: every
trajectory from the start joints, as before.

The first waypoint of each trajectory is its start; the grasp test puts the arm there before each
grasp. `--start_seed` makes the starts repeatable: a scene's random numbers come from the seed and
its directory name. The variance is recorded in `trajectorys.json` (and with a setup in
`setup.json`): trajectories planned with another one are planned again, and with a setup a scene
counts as done only for its own variance. Without a setup, as before, only whether the file is
there counts.

### Collision checking: meshes or an ESDF grid

With `--motion_gen_collision_checker_type MESH` (the default) cuRobo checks the scene's objects as
their meshes: for every robot sphere, in every optimisation step, it searches each object's
triangles for the closest one - most of the planning time (UR5e, a batch of 50 grasps: IK 15.6 s
with the objects, 0.13 s with the table alone). With `ESDF` (`esdf.py`) the objects' meshes become,
once per scene, a grid of voxels holding the signed distance to the nearest surface (voxel size
`--motion_gen_esdf_voxel_size`, default 5 mm), which cuRobo's `VOXEL` checker looks up; the
collision table stays a cuboid. A batch of 50 then takes ~6–10 s instead of ~100–130 s, the grid
0.3–0.6 s per scene. Checked against the full meshes, no trajectory planned with the grid collides;
the grid's distances lie ~1 mm (median, 5 mm voxels) from the meshes'. The trajectories come out
somewhat longer (~1.2 s instead of ~0.95 s).

The grid's GPU memory is allocated at the start, for 2^25 voxels (134 MB): cuRobo captures its
CUDA graphs on it, so every scene's grid goes into that memory - one whose objects (plus the reach
of the largest robot sphere) need more voxels at the chosen size gets coarser voxels, which the
output says (`ESDF: ... Voxel ... (statt ...)`). Scenes planned with either checker count as done
alike; the choice only changes what is planned from then on.

### Debugging: fewer trajectories per object

`--max_trajectories N` (0, the default: all) tries an object's grasps in random order, stops planning
once a batch has brought N trajectories and moves on to the next object; only those N are tested. The
order is another one in every run (until 2026-12-11 it was the file's, which has a contact pair's
grasps one after the other). The output gets `_maxN` in its name (`trajectorys_max5.json`,
`dataset_max5.json`), apart from a full run's. A full run's `trajectorys.json`, where there is one,
gives N picked at random instead of planning again, saved as `trajectorys_maxN.json`; once that file
is there, later runs with the same N take its grasps (`--rerun` picks anew). A scene with a full run's `dataset.json` counts as done for a limited run as well.

### Several scenes in one run

Isaac Sim starts a scene's objects where the ones at the same prim path stood in the run's first scene;
`viewer.reset` puts them back to their own places. Until 2026-12-11 it did not: in every scene after the
first, an object whose name the first scene has as well stood at its place there while the scene's
first object was tested. Results of that first object from such runs are not reliable (`--retest`).

### A run stopped in the middle of a scene

A scene's output is written once the scene is done - for a large one hours of planning
(`trajectorys.json`) and of tests (`dataset.json`). So that a run stopped in between (a crash, the
kernel's OOM killer, the page's stop) does not start the scene from nothing again, each object is
saved on its own as soon as it is planned and again once it is tested (`partial_output.py`): in
`trajectorys.json.partial/` and `dataset.json.partial/` beside the output (with `_maxN` and the
test set's name as those have them), one file per object, with what the run was in `run.json`.

The next run like it goes on there: it plans only the objects left - the start variance's random
numbers as they were, so the starts are the same as in one run - and tests only the objects left,
taking the others' results as they are. Like means: the same robot, setup, grasps file (as it was),
start variance, `--max_trajectories`, `--objects` and planner settings for the trajectories; for
the results also the same test set and the same trajectories. A run with another one starts the
scene anew and overwrites the directory. Once the scene's output file is written its directory
goes; the output files themselves are written whole or not at all (`.tmp`, then renamed). The page
and the demo recorder know only the output files: a scene with a `.partial` directory is not done.

A retest (`--retest`) stopped after some scenes tests the scenes it has done already anew when run
again; `--indices` picks where it goes on.

Going on is not quite the same as one run through, in either part. cuRobo does not plan exactly the
same twice anyway: the starts are the same, but even in two whole runs about a third of the
trajectories came out of a different length. And a grasp's simulation depends a little on what the
process simulated before it: the objects tested after going on get the results a run with
`--objects` for just them gets, bit for bit - against one run through, the slip differed by 0.1-0.3
mm and 0.5° in the median, single borderline grasps by millimetres, and 5 of 57 grasps ended a
stage apart (scenes_test/scene_0, 20 trajectories per object, measured 2026-10-26).
