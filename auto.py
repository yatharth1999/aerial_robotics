#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
auto.py - Arm -> takeoff -> AUTO mission -> centre over AprilTag -> QLAND

Behavior:
1. Enter GUIDED
2. Arm
3. Take off to TAKEOFF_ALT
4. Switch to AUTO and fly the preloaded mission
5. When AprilTag is stable, switch to QLOITER and align over the tag
6. If below 10 m and the tag is lost continuously for 10 s, switch to QLAND
7. Otherwise continue correcting over the tag and descending when centred
"""

import math
import rospy
import tf.transformations

from mavros_msgs.msg import State, OverrideRCIn
from mavros_msgs.srv import CommandBool, CommandBoolRequest
from mavros_msgs.srv import SetMode
from mavros_msgs.srv import CommandTOL, CommandTOLRequest
from apriltag_ros.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped


# ---------------------------------------------------------------------------
# Config
# ---------------------------------------------------------------------------
NS = "minihawk_SIM"
TAKEOFF_ALT = 10.0

# AprilTag must be seen this many consecutive frames before leaving AUTO
TAG_STABLE_FRAMES = 8

# Landing fallback rule:
# once below this altitude, if tag is not seen for TAG_LOST_TIMEOUT seconds,
# initiate QLAND
TAG_LOST_ALT_THRESHOLD = 10.0
TAG_LOST_TIMEOUT = 10.0


# ---------------------------------------------------------------------------
# Global state
# ---------------------------------------------------------------------------
current_mode = ""
armed = False
altitude = 0.0

aruco_detected = False
aruco_x = 0.0
aruco_y = 0.0
aruco_z = 0.0
aruco_yaw = 0.0
tag_stable = 0

# Track tag visibility timing
last_tag_seen_time = None
tag_lost_start_time = None

sm_state = "GUIDED"
state_entered_at = None
arm_attempts = 0
takeoff_sent = False

rc_pub = None
arm_srv = None
mode_srv = None
takeoff_srv = None


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------
def set_mode(mode):
    try:
        mode_srv(custom_mode=mode)
        rospy.loginfo("[AUTO] Mode -> %s", mode)
    except rospy.ServiceException as e:
        rospy.logwarn("[AUTO] set_mode(%s) failed: %s", mode, e)


def do_arm():
    try:
        req = CommandBoolRequest()
        req.value = True
        return arm_srv(req).success
    except rospy.ServiceException as e:
        rospy.logwarn("[AUTO] arm failed: %s", e)
        return False


def do_takeoff(alt):
    try:
        req = CommandTOLRequest()
        req.altitude = alt
        return takeoff_srv(req).success
    except rospy.ServiceException as e:
        rospy.logwarn("[AUTO] takeoff failed: %s", e)
        return False


def publish_rc(roll=1500, pitch=1500, throttle=1500, yaw=1500):
    msg = OverrideRCIn()
    msg.channels = [
        int(roll), int(pitch), int(throttle), int(yaw),
        1800, 1000, 1000, 1800,
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    ]
    rc_pub.publish(msg)


def time_in_state():
    return (rospy.Time.now() - state_entered_at).to_sec()


def transition(new_state):
    global sm_state, state_entered_at, tag_stable, tag_lost_start_time
    rospy.loginfo("[AUTO] %s -> %s  (alt=%.1f m  mode=%s)",
                  sm_state, new_state, altitude, current_mode)
    sm_state = new_state
    state_entered_at = rospy.Time.now()
    tag_stable = 0
    tag_lost_start_time = None


# ---------------------------------------------------------------------------
# Subscribers
# ---------------------------------------------------------------------------
def state_cb(msg):
    global current_mode, armed
    current_mode = msg.mode
    armed = msg.armed


def pose_cb(msg):
    global altitude
    altitude = msg.pose.position.z


def detection_callback(data):
    global aruco_detected, aruco_x, aruco_y, aruco_z, aruco_yaw
    global tag_stable, last_tag_seen_time, tag_lost_start_time

    if not data.detections:
        aruco_detected = False
        tag_stable = 0
        return

    aruco_detected = True
    tag_stable += 1
    last_tag_seen_time = rospy.Time.now()
    tag_lost_start_time = None

    pose = data.detections[0].pose.pose.pose
    aruco_x = pose.position.x
    aruco_y = pose.position.y + 1.0   # camera y offset correction
    aruco_z = pose.position.z

    q = (
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w
    )
    _, _, aruco_yaw = tf.transformations.euler_from_quaternion(q)


# ---------------------------------------------------------------------------
# Control loop
# ---------------------------------------------------------------------------
def control_loop(_event):
    global arm_attempts, takeoff_sent, tag_lost_start_time

    # --------------------------------------------------------------- GUIDED
    if sm_state == "GUIDED":
        if current_mode == "GUIDED":
            transition("ARMING")
        else:
            rospy.loginfo_throttle(3.0, "[AUTO] Requesting GUIDED mode...")
            set_mode("GUIDED")

    # --------------------------------------------------------------- ARMING
    elif sm_state == "ARMING":
        if armed:
            transition("TAKEOFF")
        elif time_in_state() > 2.0 * max(1, arm_attempts):
            rospy.loginfo("[AUTO] Arming attempt %d...", arm_attempts + 1)
            if do_arm():
                arm_attempts = 0
            else:
                arm_attempts += 1

            if arm_attempts > 5:
                rospy.logerr("[AUTO] Arm failed - giving up")
                rospy.signal_shutdown("Arm failed")

    # -------------------------------------------------------------- TAKEOFF
    elif sm_state == "TAKEOFF":
        if altitude >= TAKEOFF_ALT * 0.8:
            transition("AUTO_MISSION")
        elif (not takeoff_sent) or time_in_state() > 5.0:
            rospy.loginfo("[AUTO] Sending takeoff to %.1f m...", TAKEOFF_ALT)
            do_takeoff(TAKEOFF_ALT)
            takeoff_sent = True

    # --------------------------------------------------------- AUTO_MISSION
    elif sm_state == "AUTO_MISSION":
        if current_mode != "AUTO":
            rospy.loginfo_throttle(
                3.0,
                "[AUTO] Waiting for AUTO mode (currently %s)...",
                current_mode
            )
            set_mode("AUTO")
            return

        rospy.loginfo_throttle(
            5.0,
            "[AUTO] AUTO_MISSION  mode=%s  stable=%d/%d",
            current_mode, tag_stable, TAG_STABLE_FRAMES
        )

        if tag_stable >= TAG_STABLE_FRAMES:
            rospy.loginfo("[AUTO] Tag stable - switching to QLOITER")
            set_mode("QLOITER")
            transition("ALIGN")

    # ---------------------------------------------------------------- ALIGN
    elif sm_state == "ALIGN":
        # Tag lost handling:
        # once below 10 m, if tag is lost for 10 continuous seconds -> land
        if not aruco_detected:
            if altitude < TAG_LOST_ALT_THRESHOLD:
                if tag_lost_start_time is None:
                    tag_lost_start_time = rospy.Time.now()
                    rospy.loginfo(
                        "[AUTO] Tag lost below %.1f m - starting %.1f s timer",
                        TAG_LOST_ALT_THRESHOLD,
                        TAG_LOST_TIMEOUT
                    )

                elapsed = (rospy.Time.now() - tag_lost_start_time).to_sec()
                rospy.loginfo_throttle(
                    1.0,
                    "[AUTO] Tag lost below %.1f m for %.1f / %.1f s",
                    TAG_LOST_ALT_THRESHOLD,
                    elapsed,
                    TAG_LOST_TIMEOUT
                )

                if elapsed >= TAG_LOST_TIMEOUT:
                    transition("DONE")
                    return
            else:
                tag_lost_start_time = None
            
            publish_rc(throttle=1500)
            rospy.loginfo_throttle(2.0, "[AUTO] Tag lost - hovering {:.1f} m".format(altitude))
                

        # Tag visible again, clear timer
        tag_lost_start_time = None

        x = aruco_x
        y = aruco_y
        z = aruco_z
        yaw = aruco_yaw

        # Square-root proportional control
        if x < 0:
            roll_cmd = 1500 + (-math.sqrt(abs(x)) * 50)
        else:
            roll_cmd = 1500 + (math.sqrt(abs(x)) * 50)

        if y < 0:
            pitch_cmd = 1500 + (math.sqrt(abs(y)) * 50)
        else:
            pitch_cmd = 1500 + (-math.sqrt(abs(y)) * 50)

        if yaw < 0:
            yaw_cmd = 1500 + (-math.sqrt(abs(yaw)) * 100)
        else:
            yaw_cmd = 1500 + (math.sqrt(abs(yaw)) * 100)

        # same relaxed centering logic as your original code
        centred = abs(x) < 0.5 and (abs(y) - 1) < 0.5 and abs(yaw) < 0.2

        if centred:
            throttle_cmd = 1400
            rospy.loginfo("[AUTO] Centred - descending  z=%.2f m", z)
        else:
            throttle_cmd = 1500
            rospy.loginfo_throttle(
                1.0,
                "[AUTO] ALIGN  x=%.3f  y=%.3f  yaw=%.3f  roll=%d  pitch=%d  yaw_cmd=%d",
                x, y - 1.0, yaw, roll_cmd, pitch_cmd, yaw_cmd
            )

        publish_rc(
            roll=roll_cmd,
            pitch=pitch_cmd,
            throttle=throttle_cmd,
            yaw=yaw_cmd
        )

    # ------------------------------------------------------------------ DONE
    elif sm_state == "DONE":
        publish_rc()
        rospy.loginfo("[AUTO] Switching to QLAND")
        set_mode("QLAND")
        rospy.sleep(10)
        rospy.signal_shutdown("Precision landing complete")


# ---------------------------------------------------------------------------
# Setup
# ---------------------------------------------------------------------------
def main():
    global rc_pub, arm_srv, mode_srv, takeoff_srv, state_entered_at

    rospy.init_node("auto_precision_landing")
    state_entered_at = rospy.Time.now()

    rc_pub = rospy.Publisher(
        "/{}/mavros/rc/override".format(NS),
        OverrideRCIn,
        queue_size=10
    )

    for svc in [
        "/{}/mavros/cmd/arming".format(NS),
        "/{}/mavros/set_mode".format(NS),
        "/{}/mavros/cmd/takeoff".format(NS)
    ]:
        rospy.wait_for_service(svc)

    arm_srv = rospy.ServiceProxy(
        "/{}/mavros/cmd/arming".format(NS),
        CommandBool
    )
    mode_srv = rospy.ServiceProxy(
        "/{}/mavros/set_mode".format(NS),
        SetMode
    )
    takeoff_srv = rospy.ServiceProxy(
        "/{}/mavros/cmd/takeoff".format(NS),
        CommandTOL
    )

    rospy.Subscriber(
        "/{}/mavros/state".format(NS),
        State,
        state_cb
    )
    rospy.Subscriber(
        "/{}/mavros/local_position/pose".format(NS),
        PoseStamped,
        pose_cb
    )
    rospy.Subscriber(
        "/{}/MH_usb_camera_link_optical/tag_detections".format(NS),
        AprilTagDetectionArray,
        detection_callback
    )

    rospy.Timer(rospy.Duration(1.0 / 30.0), control_loop)

    rospy.loginfo(
        "[AUTO] Ready: GUIDED -> ARMING -> TAKEOFF -> AUTO_MISSION -> ALIGN -> DONE"
    )
    rospy.spin()


if __name__ == "__main__":
    main()