# One detected object, in pixel coordinates of the source image.
# (x, y) is the top-left corner of the box, w and h its width and height.
float64 x
float64 y
float64 w
float64 h

# Bonus: estimated 3D pose of the object in the camera optical frame
# (x right, y down, z forward, metres), from a pinhole model and the known
# real size of a face or box. Orientation is the in-image rotation about z.
geometry_msgs/Pose pose
