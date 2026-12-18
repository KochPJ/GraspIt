# One object in the stored scene: what the CirLog camera detected, plus where it actually is
# in the robot's frame.
#
# This is steribot_interfaces/msg/InstrumentDetection with the answers a mover needs bolted on.
# InstrumentDetection stops at pixels - it says "an instrument is in this box" and leaves the
# reprojection and the grasp to the caller. By the time an object reaches this message both have
# already been done once, by the node that owns the scene, so every consumer sees the same
# numbers instead of re-deriving them (and re-deriving them from a LATER camera frame, in which
# the tray may have moved).

# Identifiers exactly as the camera reports them. `id` is the prediction-set id and changes every
# inference cycle; `stack_id` is the tracker's identity for the physical object and survives
# across cycles, so it is the one to match on when following an instrument from frame to frame.
string id
string stack_id

# What the camera calls it: the real catalogue code ("BT623R", "BM036R") with formatted_results
# on, or "INSTRUMENT" with it off.
string class_name

# `class_name` run through the operator-editable lookup table (data/instrument_names.json).
# Falls back to `class_name` itself when the code is not in the table, so this is always safe to
# display and never empty.
string display_name

# The name a person SAYS for this particular object, and the one a voice command is resolved
# against - `display_name`, plus a discriminator letter when the scene holds more than one of
# them ("Schere A", "Schere B", lettered left to right across the image).
#
# Unlike `display_name` this is a property of the whole DETECTION, not of the object alone: the
# letters are handed out when the camera looks, and then stay fixed until it looks again.
# Picking up "Schere A" leaves the other one as "Schere B" - an operator may be speaking against
# those words, several of them in one sentence. A rename in the lookup table changes the name half
# and keeps the letter, unless that would give two objects the same label.
#
# Empty only when the object has no usable name at all, which also means it cannot be commanded.
string label

# 0..1, parsed out of `description` - the camera's formatted response has no numeric confidence
# field of its own.
float32 confidence

# Whether the camera could see the whole instrument: "free", "covered", or "" when it did not
# say. A covered instrument is a poor grasp target - most of it is under something else.
string state

# The camera's own sentence about this detection. Kept verbatim: it is the only place confidence
# and state are stated, so if either parse ever looks wrong, this is the ground truth.
string description

# Axis-aligned box in the pixels of the image published on /cirlog/image_raw/compressed - the
# same coordinate system as grasp_transformer_msgs/srv/DetectGrasp's `roi` and
# steribot_interfaces/srv/PixelToBase's u/v, so it can be fed to either with no conversion.
sensor_msgs/RegionOfInterest bbox

# The same box as the camera returned it: [x, y, width, height] normalised to 0..1.
float32[4] bbox_normalized

# Long axis of the segmentation mask, in radians, from the camera's PCA orientation; NaN when the
# camera reported none. This is the instrument's own orientation, NOT a grasp direction - do not
# feed it to the gripper. `grasp_angle` below is the one for that.
float32 orientation

# The best grasp found inside `bbox`, as grasp_transformer ranked them (highest quality first, so
# this is grasps[0]). All in the same published-image pixels as `bbox`.
#
# has_grasp is false when the grasp pass found nothing above threshold or failed outright - the
# detection is still real and still worth reporting, it just has no pick for it. Check it before
# reading any grasp_* field; they are all zero when it is false.
bool has_grasp
float32 grasp_u
float32 grasp_v
# Direction the jaws travel when closing, atan2(dy, dx) in the pixel frame; y points down, so a
# positive angle appears clockwise on screen. Wrapped to (-pi/2, +pi/2].
float32 grasp_angle
# `grasp_width` is measured ALONG grasp_angle and is the gripper opening; `grasp_height` is
# perpendicular to it and is the finger width.
float32 grasp_width
float32 grasp_height
float32 grasp_quality

# Where the object is, on the work plane, in the frame named by SceneState's header.frame_id
# (normally `base`, the UR pendant frame). This is the reprojection already done once.
#
# has_position is false when the reprojection failed - no camera_info yet, no TF, or the ray
# missing the plane. Everything else about the object is still valid.
bool has_position
geometry_msgs/Point position

# Which pixel `position` came from:
#   "grasp"        the grasp centre - the point the gripper should close around, and the one to
#                  use for a pick.
#   "bbox_center"  the centre of the detection box, used when there is no grasp. Good enough to
#                  say where the object is, NOT a pick target: on a long instrument the box
#                  centre can sit off the metal entirely.
#   "none"         reprojection failed; has_position is false.
string position_source

# Id of the container (Ablageort) this object's `position` falls inside, or "" when it is outside
# every one of them. Point-in-polygon against SceneContainer.footprint, ignoring z.
string container_id
