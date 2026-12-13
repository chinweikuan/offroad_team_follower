# What the student policy sees at one time step, on /observation (ADRs 0006, 0009, 0010,
# 0022).
# Only relative and local information. History is not included: the recorder keeps the
# sequence, and training decides how many steps to stack.

std_msgs/Header header

# The robot itself: velocity in its own frame, and roll and pitch against gravity.
float32 linear_velocity   # m/s, forward
float32 angular_velocity  # rad/s, counterclockwise
float32 roll              # rad
float32 pitch             # rad, positive nose down

# The leader, from the beacon (assumed perfect): relative to the robot, x forward, y left.
float32 leader_x
float32 leader_y

# The team members, one slot each, in a fixed order.
MemberObservation[] members

# Terrain around the robot, rotated with it (ADR 0010): TERRAIN_SIZE x TERRAIN_SIZE cells
# of TERRAIN_RESOLUTION m. Cell (i, j) is at index i * TERRAIN_SIZE + j, with its center at
# x = (i + 0.5 - TERRAIN_SIZE / 2) * TERRAIN_RESOLUTION (forward) and
# y = (j + 0.5 - TERRAIN_SIZE / 2) * TERRAIN_RESOLUTION (left).
uint8 TERRAIN_SIZE=16
float32 TERRAIN_RESOLUTION=0.75
# The highest terrain cost (Nav2 values, without inflation) among the costmap cells inside.
uint8[256] terrain_cost
# The fraction of those cells whose ground was seen, 0 to 1.
float32[256] terrain_seen

# The leader's path (ADR 0022): the breadcrumbs the baseline follows (ADR 0018), built
# from the beacon and the robot's motion as the baseline builds them, whatever method
# drives. Its points relative to the robot (x forward, y left), from KEEP_BEHIND m behind
# it to the far end, about 1 m apart. Empty before the episode starts.
float32[] leader_path_x
float32[] leader_path_y
