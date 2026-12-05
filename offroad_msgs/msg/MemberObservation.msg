# One team member's slot in the observation (ADR 0009). The slot order is fixed, so a
# member's history stays in one place.

uint8 id
bool detected
# offroad_msgs/PersonDetection.ZONE_NEAR or ZONE_FAR; 0 when not detected.
uint8 zone
# Relative to the robot, in meters: x forward, y left. 0 when not detected.
float32 x
float32 y
