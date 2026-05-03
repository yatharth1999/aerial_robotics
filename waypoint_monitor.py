#!/usr/bin/env python
import rospy
from mavros_msgs.msg import WaypointReached, State
from geometry_msgs.msg import PoseStamped
from apriltag_ros.msg import AprilTagDetectionArray

current_mode = ""
altitude     = 0.0


def state_cb(msg):
    global current_mode
    current_mode = msg.mode


def pose_cb(msg):
    global altitude
    altitude = msg.pose.position.z


def waypoint_reached_cb(msg):
    print("[WAYPOINT REACHED] seq=%d  mode=%s  alt=%.1f m" % (
        msg.wp_seq, current_mode, altitude))


def tag_cb(msg):
    if not msg.detections:
        return
    det = msg.detections[0]
    pos = det.pose.pose.pose.position
    ori = det.pose.pose.pose.orientation
    print("[APRILTAG] id=%s  x=%.3f  y=%.3f  z=%.3f  qx=%.3f  qy=%.3f  qz=%.3f  qw=%.3f  alt=%.1f m" % (
        det.id, pos.x, pos.y, pos.z,
        ori.x, ori.y, ori.z, ori.w,
        altitude))


rospy.init_node("waypoint_monitor")

rospy.Subscriber("/minihawk_SIM/mavros/state",               State,                  state_cb)
rospy.Subscriber("/minihawk_SIM/mavros/local_position/pose", PoseStamped,            pose_cb)
rospy.Subscriber("/minihawk_SIM/mavros/mission/reached",     WaypointReached,        waypoint_reached_cb)
rospy.Subscriber("/minihawk_SIM/MH_usb_camera_link_optical/tag_detections",
                 AprilTagDetectionArray, tag_cb)

print("Waiting for AprilTag detections and waypoints...")
rospy.spin()
