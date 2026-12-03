#!/usr/bin/env python3
"""Publish the handheld viewer frame from measured world-frame SLAM odometry."""
import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, Vector3
from nav_msgs.msg import Odometry


def main():
    rospy.init_node("handheld_view_tf")
    drone_id = rospy.get_param("~drone_id")
    broadcaster = tf2_ros.TransformBroadcaster()

    def publish(odom):
        if (odom.header.frame_id, odom.child_frame_id) != ("world", "body"):
            rospy.logwarn_throttle(5, "Handheld view requires world/body visual odometry")
            return
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        if (odom.header.stamp.is_zero() or not all(math.isfinite(v) for v in (p.x, p.y, p.z))
                or not math.isclose(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w, 1, abs_tol=0.001)):
            rospy.logwarn_throttle(5, "Invalid handheld view pose")
            return
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = f"base{drone_id}"
        tf.transform.translation = Vector3(x=p.x, y=p.y, z=p.z)
        tf.transform.rotation = q
        broadcaster.sendTransform(tf)

    rospy.Subscriber(f"/drone_{drone_id}_visual_slam/odom", Odometry, publish, queue_size=5)
    rospy.spin()


if __name__ == "__main__":
    main()
