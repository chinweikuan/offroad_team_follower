# One person the robot detects (ADR 0009).

uint8 ZONE_NEAR=1   # within 3 m, all around (stands for lidar clustering)
uint8 ZONE_FAR=2    # 3 to 20 m, ahead (stands for the camera and a person detector)

# The same as Person.id: tracking is assumed perfect.
uint8 id
uint8 zone

# Horizontal position relative to the robot, in meters: x forward along its heading,
# y to its left. Roll and pitch are ignored.
float32 x
float32 y
