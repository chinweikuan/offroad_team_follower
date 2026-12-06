# The episode's progress (ADR 0013), on /episode/status, latched. Published by the
# episode monitor whenever it changes.
#
# The episode starts once every node is ready: the team stands still until then, and
# its time counts from start_time. It ends at the first of the end conditions.

uint8 STATUS_WAITING = 0  # for the nodes to be ready
uint8 STATUS_RUNNING = 1
uint8 STATUS_ENDED = 2

uint8 END_NONE = 0
uint8 END_TIME = 1        # 240 s after the warm-up
uint8 END_ROUTE = 2       # the leader stopped at the end of the route
uint8 END_TIPPED = 3      # the robot tilted more than 60 degrees; a failure
uint8 END_STUCK = 4       # the robot stayed put while it should have followed; a failure
uint8 END_LEFT_MAP = 5    # a failure

std_msgs/Header header
uint8 status
float64 start_time  # simulated s when the episode started; -1 before
uint8 end
bool failure
string detail       # a sentence on why it ended
