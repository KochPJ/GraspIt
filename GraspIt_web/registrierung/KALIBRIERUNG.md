# Bedienung des Reiters „Registrierung“ (Calibration capture)

Übernommen aus `~/cali_demo/README.md`, Abschnitt „Calibration capture (Kalibrierung tab)“, am
2026-12-09, damit GraspIt_web ohne `~/cali_demo` auskommt. Dort hieß der Reiter „Kalibrierung“ und
lief unter `http://<rechner>:5000`; hier ist es der Reiter **Registrierung**. Starten, Dienste und
Einstellungen: `README.md`, Abschnitt „Registrierung“. `calib_data/` ist hier
`registrierung/calib_data` (oder `CALIB_DATA_DIR`), der Stopp liegt oben auf der Seite.

Operator flow:

1. **Freedrive AN**, move the arm by hand, **Pose speichern** at every pose, **Freedrive AUS**.
2. Name it and **Speichern** -> `calib_data/trajectories/<name>.json`.
3. Pick a trajectory, **Laden**, set **Startindex/Endindex** (0-based, inclusive),
   **Start + Fotos**. **Pause** stops after the pose in progress; **Fortsetzen** carries on.
   The red **Stopp** in the title bar halts the arm mid-move (then "Weiter" there, and
   "Fortsetzen" here - the interrupted pose is driven to and photographed again).
4. **Nur fahren** drives the same range without photos and without a capture folder (the
   snapshot service need not be up). With Startindex = Endindex it brings the arm back to one
   recorded pose, e.g. to compare the live view with that pose's `cam_1__replay_NNN.png`.
5. **Greifpose anfahren (ohne Greifen)**: pick a `pendant_dataset*.json` (found anywhere under
   `calib_data/`), an object and a grasp rank, then **Anfahren**: straight up (LIN) to a travel
   plane at *Sicherheitshöhe* above the highest grasp in the file, across (PTP) to above the
   grasp, straight down (LIN) onto it. The gripper is not commanded - open it first. Picking
   another grasp and **Anfahren** again goes up, across and down the same way. **Hochfahren**
   only rises to the plane. **Stopp** next to them is the title bar's Stopp (halts the arm
   mid-move, never disabled); after "Weiter" up there, the interrupted run is not resumed - press
   Anfahren or Hochfahren again. While the gripper sits at a grasp, replays are refused until
   **Hochfahren**: a PTP from down there could sweep it through the objects.
   **TCP z (mm)** and **Fingerdrehung rz (°)** show the file's TCP (`tcp_p`: distance along tool
   Z and the turn about it, i.e. along which flange axis the fingers close - 90° in the
   2026-11-26 file, fingers along flange X). Left alone, the file's flange poses are driven to as
   they are, TCP and finger turn included. Edited, the file's TCP pose (grasp point + finger
   direction) is driven to with that TCP instead (flange = tcp_pose * tcp^-1); the override is
   remembered in the browser and "Werte aus Datei" drops it. It only affects these moves -
   ur_mover's TCP (`UR_TCP_Z_M`) and the pendant's stay as they are, and the target is
   re-expressed for ur_mover's TCP before sending.
   **Aufricht-Grenze TCP z (mm)** is `moveit_servo_il_controller`'s `z_alignment_threshold`
   (default 10 mm, read and set live via `GET/POST /api/calib/alignment`, -100 to 300 mm). Below
   it that controller turns the gripper upright in every mode, IDLE included - so a grasp whose
   TCP ends lower gets straightened as soon as ur_mover hands the arm back, about the flange
   (the fingertips swing sideways, ~25 mm at 9° tilt). Lower it below the grasp, e.g. -50 mm
   for practically off (the SpaceMouse z floor at -44 mm stays). Not persisted: a restart of
   that container brings back 10 mm.
   **Alle greifen + ablegen** (after a confirmation) runs through every object that has a rank-1
   grasp, in file order: gripper open first, then per object up/across/down as above, close,
   straight up (LIN back to the pose above the grasp), across at the plane (orientation kept; a
   JOINT move whose goal `ur_kinematics.py` solves from the current joints along the straight
   line, because MoveIt's KDL check refused some of these reachable goals with error -31; the
   joint path may not take the TCP more than 1 cm lower) until the grasp point is above the drop
   point *Ablage x / y* - one point for all
   objects, default x 34.0 / y -22.1 cm, "Hier ablegen" takes the TCP's current x/y, remembered
   in the browser - then open, at the plane, so the object drops (~18 cm with the 2026-11-26
   file). It refuses to start while the
   *Aufricht-Grenze* is not below the lowest grasp's robot TCP (that controller would twist the
   gripper between arriving and closing). The final message lists which objects the Robotiq
   reported gripped (gOBJ 2) and which closed empty. Stopp ends the run; a gripped object stays in
   the jaws - **Greifer öffnen** (`POST /api/calib/gripper/open`) lets go. Route:
   `POST /api/calib/grasps/pick_all`.
6. **Foto überlagern** (above the live view) lays a stored photo `captures/<run>/cam_1__replay_NNN.png`
   over the stream, with *Deckkraft* and an optional *Differenz* blend (unchanged areas go dark,
   moved objects light up) - to push moved objects back where they were. It only lines up when
   the arm stands at that photo's pose ("Bereich auf NNN setzen", then "Nur fahren") and the
   stream is the full-frame `…_voll` camera; a different aspect ratio is flagged. The run of the
   loaded trajectory is picked by default. Routes: `GET /api/calib/captures`,
   `GET /api/calib/captures/<run>/image/<index>`.
7. **Greifposen-Aufnahme** (the *acquisition* tab, added 2026-12-01). In *New Task* / edit task,
   *Vordefinierte Greifposen* stores a grasp file, TCP z / *Fingerdrehung* and *Sicherheitshöhe*
   with the task (`grasp_run` in `tasks.json`; the TCP fields start from what the Kalibrierung tab
   remembers in the browser). For such a task **Start Recording (Greifposen)** takes every object's
   rank-1 grasp in file order, **one bag per object**: up to the plane, gripper open, across to
   above the object (not recorded), start recording, 0.5 s still, straight down, close, straight
   up - stop recording. Then
   the arm waits until the jaws are open - *Greifer öffnen* in the panel, or the SpaceMouse's open
   button (robotiq_gripper's spacenav node; the run only sees the gripper status) - so the operator
   can take the object, and 3 s after that heads for the next one. Each bag gets a `grasp.json`
   (object, rank, result, poses); one that closed empty is renamed `bag_<stamp>_fehlgriff`, one
   cut short by Stopp or an error `bag_<stamp>_abgebrochen`. *Lauf beenden* stops after the
   current object; Stopp halts at once. While it runs, Start/Stop Recording, task changes and the
   Kalibrierung tab's grasp and replay buttons are locked. Routes: `POST /api/calib/grasps/record`,
   `…/record/release`, `…/record/finish`; progress in `GET /api/calib/state` → `grasp.record`.

What lands in `calib_data/captures/<YYYYmmdd_HHMMSS>_<trajectory>/` per run (container time, UTC):
`trajectory.json`, and per pose `cam_1__replay_NNN.png` (colour, 1280x720 uncropped, lossless),
`depth_1__replay_NNN.png` (raw z16 aligned to colour) and `NNNN.json` (flange `base -> tool0`,
TCP `base -> tool0_controller`, measured and target joints, intrinsics, depth scale). The image
names are robot_cali's, so its `calib_util.calib()` can read a run folder directly. The 14
trajectories from `~/graspit/robot_cali/data` were copied to `calib_data/trajectories/`.
