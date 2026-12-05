# All people the robot detects at one time, on /team/detections. The header's frame is
# the robot's (base_footprint); an empty list means nobody is detected.

std_msgs/Header header
PersonDetection[] detections
