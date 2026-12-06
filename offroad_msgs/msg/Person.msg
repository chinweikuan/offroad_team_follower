# A person's true state, from the simulation. Privileged: only the teacher, the
# detector and the metrics may read it.

# What the person is doing, from the team script (ADR 0012, offroad_team).
uint8 STATE_WALKING = 1
uint8 STATE_STOPPED = 2       # the leader: by the scenario, at the route's end, or in the warm-up
uint8 STATE_BACKTRACKING = 3  # the leader, walking back (S3)
uint8 STATE_RESTING = 4       # a member (S5, S6)
uint8 STATE_OVERTAKING = 5    # a member (S4, S7)
uint8 STATE_WAITING = 6       # the leader, for the last member (the team rule)

# Fixed for the whole episode.
uint8 id

# The ground under the person, in the frame of the enclosing message's header.
geometry_msgs/Point position

uint8 state
