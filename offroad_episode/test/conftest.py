"""colcon runs the packages' tests in parallel: this package's launch tests get their own
ROS domain, so that clocks and topics do not mix with other packages'. The launched
processes inherit it."""

import os

os.environ['ROS_DOMAIN_ID'] = '62'
os.environ['GZ_PARTITION'] = 'offroad_episode_test'
