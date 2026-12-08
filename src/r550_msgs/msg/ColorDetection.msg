# Single color target detection for Phase 2 HSV / pointcloud-image fusion.
# Color class: RED | GREEN | PINK
string color

# Bounding box in source image pixel coordinates (1280x720 default)
# or normalized [0.0, 1.0] coordinates when configured by detector.
float32 x_min
float32 y_min
float32 x_max
float32 y_max

# Connected-component area in pixels^2 (or normalized area fraction if bbox normalized).
float32 area

# Horizontal bearing angle in radians (+ = left / counter-clockwise).
float32 azimuth_rad

# True when map_point holds a fused 3D coordinate in the map frame.
bool has_3d_point
geometry_msgs/Point map_point
