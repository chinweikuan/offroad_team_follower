# A person's true state, from the simulation. Privileged: only the teacher, the
# detector and the metrics may read it.

# Fixed for the whole episode.
uint8 id

# The ground under the person, in the frame of the enclosing message's header.
geometry_msgs/Point position
