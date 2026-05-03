#!/usr/bin/env python
import rospy
from tf.transformations import euler_from_quaternion
from mavros_msgs.msg import State, OverrideRCIn
from mavros_msgs.srv import SetMode
from apriltag_ros.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped

# ---------------------------------------------------------------------------
# Tunable gains — adjust ERR_X/Y_SIGN first (flip ±1 until corrections go the
# right way), then increase gains if response is sluggish.
# ---------------------------------------------------------------------------
ROLL_GAIN     = 100.0
PITCH_GAIN    = 100.0
YAW_GAIN      = 80.0
ERR_X_SIGN    =  1.0   # flip to -1 if lateral correction goes the wrong way
ERR_Y_SIGN    =  1.0   # flip to -1 if longitudinal correction goes the wrong way
CENTER_THRESH =  0.08  # metres: error below this counts as "centred"
LAND_ALT      =  2.0   # metres: below this altitude QLAND is triggered
RC_NEUTRAL    = 1500
RC_MAX_DEV    = 50     # max PWM deviation from neutral during alignment

# ---------------------------------------------------------------------------
# Global state
# ---------------------------------------------------------------------------
current_mode  = ""
altitude      = 0.0
tag_pos       = None   # [x, y, z] in camera frame; None when tag not visible
tag_yaw       = 0.0

# Simple state machine: IDLE -> ALIGN_YAW -> ALIGN_POS -> DESCEND -> DONE
sm_state      = "IDLE"
centred_since = None   # rospy.Time when we first became centred

# Filled in during setup (before spin)
rc_pub        = None
set_mode_srv  = None


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def clamp(val, lo, hi):
    return max(lo, min(hi, int(round(val))))


def set_mode(mode):
    try:
        set_mode_srv(custom_mode=mode)
        rospy.loginfo("[PL] Mode -> %s", mode)
    except rospy.ServiceException as e:
        rospy.logwarn("[PL] set_mode(%s) failed: %s", mode, e)


def publish_rc(roll=RC_NEUTRAL, pitch=RC_NEUTRAL,
               throttle=RC_NEUTRAL, yaw=RC_NEUTRAL):
    msg = OverrideRCIn()
    channels = [RC_NEUTRAL] * 18
    channels[0] = roll
    channels[1] = pitch
    channels[2] = throttle
    channels[3] = yaw
    channels[4] = 1800   # flight-mode selector — keep QLOITER active
    msg.channels = channels
    rc_pub.publish(msg)


# ---------------------------------------------------------------------------
# Subscribers
# ---------------------------------------------------------------------------

def state_cb(msg):
    global current_mode
    current_mode = msg.mode


def pose_cb(msg):
    global altitude
    altitude = msg.pose.position.z


def tag_cb(msg):
    global tag_pos, tag_yaw
    if not msg.detections:
        tag_pos = None
        return
    det     = msg.detections[0]
    pos     = det.pose.pose.pose.position
    ori     = det.pose.pose.pose.orientation
    tag_pos = [pos.x, pos.y, pos.z]
    _, _, tag_yaw = euler_from_quaternion([ori.x, ori.y, ori.z, ori.w])
    rospy.logdebug("[PL] tag pos=(%.3f, %.3f, %.3f)  yaw=%.3f rad",
                   pos.x, pos.y, pos.z, tag_yaw)


# ---------------------------------------------------------------------------
# Control loop — runs at 10 Hz via rospy.Timer
# ---------------------------------------------------------------------------

def control_loop(_event):
    global sm_state, centred_since

    # ---------------------------------------------------------------- IDLE
    # Wait for the first AprilTag detection, then switch to QLOITER.
    if sm_state == "IDLE":
        if tag_pos is None:
            return
        rospy.loginfo("[PL] Tag detected — switching to QLOITER")
        set_mode("QLOITER")
        sm_state = "ALIGN_YAW"

    # ------------------------------------------------------------ ALIGN_YAW
    # Drive yaw error to zero before correcting lateral position.
    elif sm_state == "ALIGN_YAW":
        if tag_pos is None:
            publish_rc()   # hold neutral while tag is lost
            return

        yaw_cmd = clamp(RC_NEUTRAL + YAW_GAIN * tag_yaw,
                        RC_NEUTRAL - RC_MAX_DEV,
                        RC_NEUTRAL + RC_MAX_DEV)
        publish_rc(yaw=yaw_cmd)
        rospy.loginfo("[PL] ALIGN_YAW  yaw_err=%.3f rad  cmd=%d", tag_yaw, yaw_cmd)

        if abs(tag_yaw) < 0.10:   # ~6 degrees
            rospy.loginfo("[PL] Yaw aligned — moving to position alignment")
            sm_state = "ALIGN_POS"

    # ------------------------------------------------------------ ALIGN_POS
    # Proportional roll/pitch to centre over the tag.
    elif sm_state == "ALIGN_POS":
        if tag_pos is None:
            publish_rc()
            sm_state = "ALIGN_YAW"   # re-acquire yaw when tag reappears
            return

        # Camera optical frame → body frame sign correction.
        # tag_pos[0] = lateral offset, tag_pos[1] = longitudinal offset.
        err_x = ERR_X_SIGN * tag_pos[0]
        err_y = ERR_Y_SIGN * tag_pos[1]

        # Small deadband to avoid high-frequency chatter near centre
        if abs(err_x) < 0.02: err_x = 0.0
        if abs(err_y) < 0.02: err_y = 0.0

        roll_cmd  = clamp(RC_NEUTRAL + ROLL_GAIN  * err_x,
                          RC_NEUTRAL - RC_MAX_DEV, RC_NEUTRAL + RC_MAX_DEV)
        pitch_cmd = clamp(RC_NEUTRAL + PITCH_GAIN * err_y,
                          RC_NEUTRAL - RC_MAX_DEV, RC_NEUTRAL + RC_MAX_DEV)
        publish_rc(roll=roll_cmd, pitch=pitch_cmd)

        rospy.loginfo("[PL] ALIGN_POS  err=(%.3f, %.3f)  roll=%d  pitch=%d",
                      err_x, err_y, roll_cmd, pitch_cmd)

        centred = abs(err_x) < CENTER_THRESH and abs(err_y) < CENTER_THRESH
        if centred:
            if centred_since is None:
                centred_since = rospy.Time.now()
            held = (rospy.Time.now() - centred_since).to_sec()
            rospy.loginfo("[PL] Centred for %.1f / 2.0 s", held)
            if held >= 2.0:
                centred_since = None
                sm_state = "DESCEND"
        else:
            centred_since = None

    # -------------------------------------------------------------- DESCEND
    # Keep centred while sinking slowly until low enough for QLAND.
    elif sm_state == "DESCEND":
        if tag_pos is None:
            publish_rc()
            sm_state = "ALIGN_YAW"
            return

        err_x = ERR_X_SIGN * tag_pos[0]
        err_y = ERR_Y_SIGN * tag_pos[1]
        if abs(err_x) < 0.02: err_x = 0.0
        if abs(err_y) < 0.02: err_y = 0.0

        roll_cmd  = clamp(RC_NEUTRAL + ROLL_GAIN  * err_x,
                          RC_NEUTRAL - RC_MAX_DEV, RC_NEUTRAL + RC_MAX_DEV)
        pitch_cmd = clamp(RC_NEUTRAL + PITCH_GAIN * err_y,
                          RC_NEUTRAL - RC_MAX_DEV, RC_NEUTRAL + RC_MAX_DEV)
        publish_rc(roll=roll_cmd, pitch=pitch_cmd, throttle=1475)

        rospy.loginfo("[PL] DESCEND  alt=%.1f m  err=(%.3f, %.3f)", altitude, err_x, err_y)

        if altitude <= LAND_ALT:
            sm_state = "DONE"

    # ---------------------------------------------------------------- DONE
    elif sm_state == "DONE":
        publish_rc()
        rospy.loginfo("[PL] Below %.1f m — switching to QLAND", LAND_ALT)
        set_mode("QLAND")
        rospy.signal_shutdown("Precision landing complete")


# ---------------------------------------------------------------------------
# Setup
# ---------------------------------------------------------------------------

rospy.init_node("precision_landing_node")

NS = rospy.get_param("~robot_namespace", "minihawk_SIM")

rc_pub = rospy.Publisher("/{}/mavros/rc/override".format(NS), OverrideRCIn, queue_size=10)

rospy.wait_for_service("/{}/mavros/set_mode".format(NS))
set_mode_srv = rospy.ServiceProxy("/{}/mavros/set_mode".format(NS), SetMode)

rospy.Subscriber("/{}/mavros/state".format(NS),               State,                  state_cb)
rospy.Subscriber("/{}/mavros/local_position/pose".format(NS), PoseStamped,            pose_cb)
rospy.Subscriber("/{}/MH_usb_camera_link_optical/tag_detections".format(NS),
                 AprilTagDetectionArray, tag_cb)

rospy.Timer(rospy.Duration(0.1), control_loop)

rospy.loginfo("[PL] Ready. Waiting for AprilTag detection...")
rospy.spin()
