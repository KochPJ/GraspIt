# One instrument found by the CirLog camera's own AI-inference pipeline.
#
# This is a DETECTION, not a grasp: it says "an instrument is here, inside this box",
# and nothing about how to pick it up. grasp_transformer owns that, and the whole point
# of this message is to hand it one object at a time instead of a whole cluttered frame.

# Identifiers as the camera reports them. `id` is the prediction-set id and changes
# every inference cycle; `stack_id` is the tracker's identity for the physical object
# and survives across cycles, so it is the one to match on when following an instrument
# from frame to frame.
string id
string stack_id

# What the camera calls it. With formatted_results on this is the real catalogue code
# ("BT623R", "BM036R"); with it off the raw detector has a single class and everything
# comes back "INSTRUMENT".
string class_name

# 0..1. The formatted response has no confidence field - it is only ever stated inside
# `description`, so this is parsed back out of that sentence.
float32 confidence

# Whether the camera could see the whole instrument: "free", "covered", or "" when it did
# not say. A covered instrument is a poor grasp target - most of it is under something
# else - so this is worth checking before picking, not just displaying.
string state

# The camera's own sentence about this detection, e.g.
# "BT623R detected with 95.7% confidence (instrument free)". Kept verbatim for the GUI
# and for logs: it is the only place confidence and state are stated, so if the parse of
# either ever looks wrong, this is the ground truth to compare against.
string description

# Axis-aligned box in the pixels of the image published on
# /cirlog/image_raw/compressed.
#
# That is deliberately the same coordinate system as
# grasp_transformer_msgs/srv/DetectGrasp's `roi` and steribot_interfaces/srv/PixelToBase's
# u/v, so a detection can be fed straight into either with no conversion - which is the
# entire reason this field exists rather than leaving callers to scale the normalised
# values below themselves.
sensor_msgs/RegionOfInterest bbox

# The same box exactly as the camera returned it: [x, y, width, height] normalised to
# 0..1. Kept so a caller working at a different resolution can re-derive pixels without
# another round trip, and so the raw camera answer stays inspectable.
float32[4] bbox_normalized

# Long axis of the segmentation mask, in radians, from the camera's PCA orientation;
# NaN when the camera reported none. This is the instrument's own orientation, NOT a
# grasp direction - do not feed it to the gripper.
float32 orientation
