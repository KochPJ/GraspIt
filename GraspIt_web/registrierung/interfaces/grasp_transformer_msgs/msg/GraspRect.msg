# One grasp rectangle, expressed in the pixel frame of the image the
# detection ran on (x to the right, y down, origin at the top-left corner of
# the FULL RESOLUTION image - the network's internal 224x224 crop is already
# mapped back out).

# Rectangle centre = the point the gripper should close around [px].
float32 center_x
float32 center_y

# Orientation of the grasp axis, i.e. the direction along which the two
# fingers travel when closing: atan2(dy, dx) in the pixel frame above, in
# radians. Because y points down, a positive angle appears clockwise on
# screen. Wrapped to (-pi/2, +pi/2].
float32 angle

# Rectangle size [px]. `width` is measured ALONG `angle` and is the gripper
# opening; `height` is measured perpendicular to it and is the finger width.
float32 width
float32 height

# Network confidence for this grasp (higher is better, roughly 0..1).
float32 quality

# The four rectangle corners, in order, same pixel frame as above.
# corners[0]->corners[1] runs along `angle` (the opening direction).
geometry_msgs/Point32[4] corners
