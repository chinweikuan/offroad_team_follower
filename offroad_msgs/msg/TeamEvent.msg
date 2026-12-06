# The scenario's event in this episode (ADR 0012), on /team/event, latched. Published
# whenever it changes, so the recorder and the metrics know what happened and when.

uint8 STATUS_NONE = 0           # the scenario has no event (S1, S8)
uint8 STATUS_PENDING = 1        # waiting for its window, or for someone who fits
uint8 STATUS_ACTIVE = 2
uint8 STATUS_DONE = 3
uint8 STATUS_NOT_TRIGGERED = 4  # nobody fitted before the window closed

std_msgs/Header header
string scenario     # S1 to S8
uint32 seed
uint8 status
float64 start_time  # s after the warm-up; -1 before the event starts
uint8[] person_ids  # whom the event concerns; the leader is 0
