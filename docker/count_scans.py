#!/usr/bin/env python3
"""Print the number of messages of one topic of a bag: count_scans.py <bag> <topic>."""
import sys

import rosbag

with rosbag.Bag(sys.argv[1]) as bag:
    print(bag.get_message_count(sys.argv[2]))
