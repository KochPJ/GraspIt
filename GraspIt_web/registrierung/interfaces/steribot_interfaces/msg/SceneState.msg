# The whole scene in one message: what is on the bench, and where things may be put down.
#
# Published latched (transient-local, depth 1) on /scene/state and returned by
# steribot_interfaces/srv/GetScene, so these are the same bytes either way - a subscriber that
# joins long after the last detection still gets the current scene immediately.

# stamp    when the objects below were last refreshed. Containers are edited independently and
#          are NOT what this stamp is about; a scene whose objects are minutes old still has
#          current containers.
# frame_id the frame every SceneObject.position and SceneContainer footprint/center/place_pose
#          is expressed in. Normally `base`, the UR teach-pendant frame that /move_to_pose
#          expects - NOT base_link, which differs from it by 180 deg about Z.
std_msgs/Header header

# Size of the CirLog image every pixel coordinate in here is expressed in. Echoed so a consumer
# drawing on its own copy of the stream can check it is drawing against the same picture.
uint32 image_width
uint32 image_height

# Empty with a valid stamp means the last detection cycle completed and found nothing - which is
# different from never having run, where the stamp is zero.
SceneObject[] objects

# Persisted across restarts; independent of whether a detection has ever run.
SceneContainer[] containers

# Spoken label of the instrument currently in the gripper, or "" when the scene believes the
# jaws are empty.
#
# It is NOT in `objects`, and that is the point: `objects` is what the camera saw lying on the
# bench in one frame, while a held instrument is somewhere nothing measured. A pick moves it out
# of that list and into here, taking its box and its grasp with it, because both describe pixels
# the instrument has left. A release clears this WITHOUT putting it back - where it landed was
# never observed, so the only honest way to locate it again is another detection.
#
# Best-effort: it tracks picks and releases this node performed. A hand moving an instrument, or
# a gripper driven by something else, will not show up here.
string held_object
