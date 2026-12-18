# data_acquisition

A ROS 2 (Humble) package and web GUI for recording rosbags: pick topics, watch the camera
streams, mark stages while recording, and review the bags afterwards. It was written for
the SteriBot cell and still drives that cell's arm, gripper and grasp detection — but that
half is optional, and everything below is about which half you get.

Two nodes, both `ros2 run data_acquisition …`:

- **`api_server`** — the FastAPI backend plus the built React GUI, on port 5000.
- **`recorder`** — owns `ros2 bag record`. `api_server` starts and stops it over
  `/start_recording` and `/stop_recording` and tells it what to record on
  `/recording_topics_select`.

## The two profiles

`DATA_ACQUIS_ROBOT` decides which one runs. It defaults to **on**, so an existing
deployment that sets nothing behaves exactly as it always did.

| | `DATA_ACQUIS_ROBOT=1` (default) | `DATA_ACQUIS_ROBOT=0` |
|---|---|---|
| Camera streams, topic selection, tasks, stage markers, recording | yes | yes |
| Bag review / annotation tab (`DATA_ACQUIS_ANNOTATION`) | yes | yes |
| Arm moves, gripper, grasp detection, pixel→base reprojection, Ablageorte, instrument catalogue | yes | **no** |
| Needs `ur_move_interfaces`, `robotiq_hand_e_gripper_interfaces`, `grasp_transformer_msgs`, `steribot_interfaces` in the workspace | yes | **no** |

Off, the backend never imports those four message packages, never creates their service
clients, and reports `features.robot: false` on `/api/status`; the GUI then leaves the
robot controls out of the page rather than rendering them permanently greyed out. It is a
stream viewer and a topic picker, and it runs on any ROS 2 Humble machine.

All of that gating lives in one file, [`data_acquisition/robot_profile.py`](data_acquisition/robot_profile.py).
Read it before adding a new robot dependency: an import of a robot message package
anywhere else at module scope puts the streams-only profile back to being unstartable.

## Running it

On a machine that is **not** the SteriBot cell, this repository's own compose file is the
streams-only profile:

```bash
DATA_ACQUIS_CAMERAS='wrist=/wrist/color/image_raw/compressed,scene=/scene_cam/image_raw/compressed' \
  docker compose up -d
```

Then open `http://<host>:5000`. On the SteriBot cell, do *not* use this file — the
top-level `steribot/docker-compose.yml` runs the same image with the robot profile on and
the interface packages mounted in.

## Configuration

Everything is an environment variable, because docker-compose is the deployment surface.

| Variable | Default | Meaning |
|---|---|---|
| `DATA_ACQUIS_ROBOT` | `1` | The robot half of the backend. See above. |
| `DATA_ACQUIS_CAMERAS` | the SteriBot cell's cameras | Which streams the GUI offers, as `name=/topic`, comma-separated. **Set this on any other machine** — the built-in default names this cell's cameras by serial number and matches nothing elsewhere. Overridable per-run by the `camera_topics` ROS parameter, which wins over both. |
| `DATA_ACQUIS_DATA_DIR` | `/ros_ws/src/data_acquisition/data` | Where tasks, containers, the scene and bag annotations are written. |
| `DATA_ACQUIS_ANNOTATION` | `0` | The bag review/annotation tab. Independent of the robot profile — it reads recorded bags and nothing else. |
| `DATA_ACQUIS_BAG_ROOTS` | see compose | Roots that tab may browse, as `id=Label=/container/path`. |
| `DATA_ACQUIS_DEMO` | `0` here, `1` on the cell | The demo tab. Draws the arm's TCP path from TF, so it has nothing to show without a robot. |
| `DATA_ACQUIS_CALIB` | `0` | The calibration-capture tab (Freedrive, record a joint trajectory, replay a range with one full-resolution photo per pose). Needs the robot profile, ur_mover's `/set_freedrive` and a camera snapshot service. |
| `DATA_ACQUIS_CALIB_CAMERA` | first camera | The stream that tab opens with, a name from `DATA_ACQUIS_CAMERAS`. |
| `DATA_ACQUIS_CALIB_SNAPSHOT` | none | The camera's snapshot service (`/<ns>/<cam>/snapshot`, see realsense's `main_multicam.py`). Without it the tab cannot take photos. |
| `DATA_ACQUIS_CALIB_DIR` | `/calib_data` | Where trajectories (`trajectories/`) and replay runs (`captures/`) are written. |
| `DATA_ACQUIS_CALIB_LABELS` | `/labels` | Object catalog for the calibration tab's "Objekte wählen" window (replaces `label.py`): one image per object, the file name is the label. "Start + Fotos" writes the picked objects as `captures/<run>/metadata.json` (label.py's format, schema 2). Compose mounts `./labels` here read-only. |
| `DATA_ACQUIS_CALIB_LABELER` | – | Name written as `labeled_by` into `metadata.json` (compose: the host's `$USER`). |
| `DATA_ACQUIS_CALIB_SETTLE_S` | `0.5` | Wait between arriving at a pose and taking its photo. |
| `DATA_ACQUIS_TEST_MODE` | `0` | Publish fake spacenav and camera data, for working on the GUI with nothing attached. |
| `DATA_ACQUIS_MOTION_MODE` | `LIN` | Robot profile only: planner for waypoint moves (`PTP`, `LIN`, `OMPL`). |

Finding your camera topics on a new machine:

```bash
ros2 topic list | grep -E 'image_raw/compressed$'
```

Only `sensor_msgs/CompressedImage` topics can be streamed; a raw `Image` topic will not
show up.

## Tests

```bash
colcon test --packages-select data_acquisition && colcon test-result --verbose
```

`test/` holds the pure-Python unit tests (`test_bag_library`, `test_scene_store`,
`test_task_planner`, `test_live_motion`) plus the ament flake8/pep257 linters. None of
them needs a robot or a running ROS graph.

## Relationship to steribot

This package used to live at `steribot/ros_ws/src/data_acquisition`. It is now its own
repository, pulled into that one under `modules/data_acquisition` and bind-mounted back
onto `/ros_ws/src/data_acquisition` inside the containers, which is the path
`DATA_ACQUIS_DATA_DIR` defaults into.
