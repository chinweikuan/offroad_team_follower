# The rule program's decision of one step (offroad_follower, ADR 0018), on `decision`
# beside the route on `plan`: what the student learns to output (ADR 0023).

std_msgs/Header header   # odom; the time the program decided

# The target: the program's path at target_s, offset to its left, in odom.
float64 target_x  # m
float64 target_y  # m
float64 speed     # m/s, the plan's speed limit
bool stand        # no route: the program stands still (offroad_follower.route)

# The same on the program's own path: the trail for the teacher, the breadcrumbs for
# the baseline.
float64 target_s  # m along the path
float64 offset    # m to its left
float64 robot_s   # m, the robot's place on it
float64 robot_d   # m
