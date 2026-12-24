#!/usr/bin/env python3
"""Write /aft_mapped_to_init to a TUM file: stamp x y z qx qy qz qw."""
import sys

import rospy
from nav_msgs.msg import Odometry


def main():
    rospy.init_node("record_odometry")
    with open(sys.argv[1], "w", buffering=1) as out:

        def write(msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            out.write("%.6f %.6f %.6f %.6f %.7f %.7f %.7f %.7f\n" % (
                msg.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w))

        rospy.Subscriber("/aft_mapped_to_init", Odometry, write, queue_size=100000, tcp_nodelay=True)
        rospy.spin()


if __name__ == "__main__":
    main()
