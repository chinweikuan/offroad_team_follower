# One step of the shared safety filter (ADR 0014), on /safety/filter: the method's
# command on /cmd_vel_raw, what the filter sent on /cmd_vel, and why they differ.

uint8 CAUSE_NONE=0        # sent unchanged
uint8 CAUSE_TERRAIN=1     # slowed or stopped for a lethal costmap cell
uint8 CAUSE_PEOPLE=2      # slowed or stopped for a person, or a cell within 1 m of one
uint8 CAUSE_NO_COMMAND=3  # no command for the timeout: stopped
uint8 CAUSE_NOT_READY=4   # the pose, the costmap or the detections have not arrived: stopped

std_msgs/Header header

# The method's command; NaN when there is none (CAUSE_NO_COMMAND).
float32 raw_linear   # m/s
float32 raw_angular  # rad/s
# The command sent to the robot.
float32 linear
float32 angular
uint8 cause
