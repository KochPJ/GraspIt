# One container ("Ablageort"): a named place target the operator drew on the CirLog stream.
#
# A container names a patch of the work plane to put things down on. Unlike the detection search
# region - which is a box the operator drags, bounding where the detector looks - this is four
# freely placed corners, so it can sit at any angle, and it carries a reprojected footprint in
# the robot's frame plus the direction to lay an instrument down in.

# Stable slug derived from `name` on creation ("Ablageort A" -> "ablageort_a"). This is the
# handle - it is what SceneObject.container_id matches against and what the REST delete path
# takes. Renaming a container does NOT change it, so references stay valid.
string id
string name

# The four corners as drawn, in the pixels of the image published on
# /cirlog/image_raw/compressed. Only x and y are used; z is always 0.
#
# Four free points rather than an axis-aligned box, and that is not only so an Ablageort can sit
# at an angle on screen. A rectangle ON THE BENCH appears as a TRAPEZOID through this camera, so
# an image-aligned box could never trace the real thing. Free corners can, which is what makes
# `place_yaw` below mean something.
geometry_msgs/Point32[] polygon

# Size of the image `polygon` was drawn against. Stored because the corners are in
# PUBLISHED-image pixels, and the CirLog node's max_width parameter decides what that resolution
# is: change it and every stored shape silently means a different patch of bench. A mismatch
# against the live /cirlog/camera_info is rescaled and flagged in `warning` rather than used
# as-is.
uint32 image_width
uint32 image_height

# The four drawn corners reprojected onto the work plane, in the frame named by SceneState's
# header.frame_id. Image order: top-left, top-right, bottom-right, bottom-left - i.e. a closed
# quadrilateral, which is what makes "is this object inside Ablageort A" a point-in-polygon test
# rather than a guess. Perspective means it is generally NOT a rectangle in the robot's frame.
#
# Empty when the reprojection failed (see `warning`).
geometry_msgs/Point[] footprint

# The shape's CENTRE PIXEL reprojected, not the centroid of `footprint`. Under perspective those
# two differ, and it is the centre pixel that matches where the operator sees the middle of the
# box on screen.
geometry_msgs/Point center

# Height above the work plane to release at, in metres. `place_pose` is `center` raised by it.
float32 place_height
geometry_msgs/Point place_pose

# Direction of the container's LONGEST EDGE, in radians in the frame above, wrapped to
# (-pi/2, +pi/2]. NaN when there is no footprint to measure.
#
# Measured on the reprojected footprint in metres, never on the drawn pixels: with the camera
# looking at the bench from an angle, the longest edge on screen is not the longest edge on the
# table, and it is the table an instrument has to fit on.
#
# This is the edge's own direction, NOT a gripper angle. To lay an instrument along the edge the
# jaws must close ACROSS it, so a placing move commands this PLUS 90 degrees (and then minus the
# gripper's mounting offset). Do not send it to the wrist as-is.
float32 place_yaw

# Empty when everything is fine. Otherwise says what is degraded - a failed corner reprojection,
# or a shape rescaled because the published image size changed since it was drawn. A container
# with a warning is still returned; it is the caller's business whether to trust it.
string warning
