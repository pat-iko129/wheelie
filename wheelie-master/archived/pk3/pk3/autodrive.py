#!/usr/bin/env python3
#
#   Node:       /autodrive
#   Publish:    /cmd_vel                geometry_msgs/Twist
#   Subscribe:  /odom                   nav_msgs/Odometry
#               /goal_pose              geometry_msgs/PoseStamped
#
#
import rclpy
import smbus
import traceback
import time
import tf2_ros

from math import pi, atan2, sqrt, cos
import numpy as np

from pk1.encoder import Encoder
from pk1.driver  import Driver
from pk2.gyro import Gyro
from shared169.planartransform  import PlanarTransform

from rclpy.time                 import Time, Duration
from rclpy.node                 import Node
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg          import Point, Quaternion, Twist, PoseStamped 
from nav_msgs.msg               import Odometry
from sensor_msgs.msg            import LaserScan       


THETA_DOT_MAX = 10.0
VEL_MAX = 5.0 #10.0  # rad/s
T_DRIVE = 8.0      # 2.25
T_TURN = 1.25
SERVORATE = 200
OBS_RANGE = 0.35
LIDAR_INC = 2*pi/1080
THETA_FINAL_THRESH = 0.05
THETA_TARGET_THRESH = 0.5
DIST_THRESH = 0.1


#
#   Utilities
#
def sat(x, limit):
    # Saturate the value to +/- the limit.
    return min(max(x, -limit), limit)

# Angle Wrap Utility.  Return the angle wrapped into +/- 1/2 of full range.
def wrap(angle, fullrange):
    return angle - fullrange * round(angle/fullrange)

def sign(x):
    if x < 0:
        return -1.0

#
#   Autodrive Node
#
class AutoDriveNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        # Incoming commands.
        self.cmdvel  = [0.0, 0.0]
        self.cmdtime = [self.get_clock().now(), self.get_clock().now()]

        # Initialize any other state variables.
        self.cur_pos_x = 0.0
        self.cur_pos_y = 0.0
        self.cur_theta = 0.0
        self.goal_pos_x = 0.0
        self.goal_pos_y = 0.0
        self.goal_theta = 0.0
        self.vel_still = 0

        # Flags
        self.received_goal = False
        self.adjust = False
        self.pause_forward = False
        self.pause_turnL = False
        self.pause_turnR = False

        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()

        # Create the publishers for the vehicle velocity commands
        self.pubcmdvel = self.create_publisher(Twist, 'cmd_vel', 10)

        # Create a subscriber to listen to current position and orientation
        # self.subodom = self.create_subscription(
        #     PoseStamped, 'pose', self.cb_odom, 10, callback_group=fastgroup)

        self.subodom = self.create_subscription(
            Odometry, 'odom', self.cb_odom, 10, callback_group=fastgroup)
        
        # Create a subscriber to listen to incoming goal position and orientation
        self.subgoal = self.create_subscription(
            PoseStamped, 'goal_pose', self.cb_goal, 10)

        self.subscan = self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)

        # Create the timer to detect last target position
        self.lastnow = self.get_clock().now()
        self.dt = 0.0
        
        # Create a TF2 listener.  The listener implicitly fills a
        # local TF buffer, so later requests can quickly retrieve the
        # needed transform information.  The buffer is filled via
        # incoming TF message callbacks, so make sure this runs in a
        # seperate thread.
        self.tfBuffer = tf2_ros.Buffer()
        tflisten      = tf2_ros.TransformListener(
        self.tfBuffer, self, spin_thread=True)


    # Shutdown
    def shutdown(self):
        # Shut down the node.
        self.destroy_node()

    def cb_goal(self, msg):
        now = self.get_clock().now()
        self.lastnow = now

        msgframe = msg.header.frame_id

        # Check ref frame from RVIZ
        # Grab the latest transform (leaving the time as zero = unspecified).
        tfparent = 'odom'
        tfchild  = msgframe
        tftime   = Time()       # Leave unspecified (defaulting to zero)
    
        try:
            tfmsg = self.tfBuffer.lookup_transform(tfparent, tfchild, tftime)
        except tf2_ros.TransformException as ex:
            # Warn if unable to get and abort the callback.
            self.get_logger().warn("Callback unable to get TF '%s' to '%s'" %
                                   (tfparent, tfchild))
            self.get_logger().warn("Exception: %s" % str(ex))
            return

        # For ease of processing, convert into a planar transform
        parent2child = PlanarTransform.fromTransform(tfmsg.transform)

        # Only convert goal pose if it is given to us in base frame
        if tfchild == 'base':
            pt = PlanarTransform(msg.pose.position.x, msg.pose.position.y, msg.pose.orientation.z, msg.pose.orientation.w)
            pt3 = parent2child * pt
            self.goal_pos_x = pt3.x()
            self.goal_pos_y = pt3.y()
        else:
            self.goal_pos_x = msg.pose.position.x
            self.goal_pos_y = msg.pose.position.y

        z = msg.pose.orientation.z
        w = msg.pose.orientation.w
        self.goal_theta = 2 * atan2(z,w)

    # Current position and orientation subscription callback
    def cb_odom(self, msg):
        now = self.get_clock().now()
        self.last_dt = self.dt
        self.dt  = (now - self.lastnow).nanoseconds * 1e-9
        
        # current position
        self.curr_pos_x = msg.pose.pose.position.x
        self.curr_pos_y = msg.pose.pose.position.y
        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w
        self.curr_theta = 2 * atan2(z,w)

        # initialize cmds
        v_cmd = 0.0
        theta_dot_cmd = 0.0        

        if self.last_dt > self.dt: # check to see if a new goal has been published
            self.received_goal = True
    	
        if self.received_goal: # goal given
            theta_target = atan2(self.goal_pos_y - self.curr_pos_y, self.goal_pos_x - self.curr_pos_x)
            theta_error = wrap(theta_target - self.curr_theta, 2*pi)
            d = sqrt((self.goal_pos_x - self.curr_pos_x)**2 + (self.goal_pos_y - self.curr_pos_y)**2)
            theta_final_error = wrap(self.goal_theta - self.curr_theta, 2*pi)

            # step 1: rotate
            if not self.adjust:
                if abs(theta_error) > THETA_TARGET_THRESH: # too far from heading
                    if not self.pause_turnL and not self.pause_turnR:
                        theta_dot_cmd = sat(theta_error/T_TURN, THETA_DOT_MAX)
                        #v_cmd = sat((d/T_DRIVE) * cos(theta_error), VEL_MAX)
                    elif self.pause_turnL:
                        theta_dot_cmd = -0.40
                    elif self.pause_turnR:
                        theta_dot_cmd = 0.40
                # step 2: drive  
                elif d > DIST_THRESH: # too far from goal pos
                    if not self.pause_forward:
                        v_cmd = sat((d/T_DRIVE) * cos(theta_error), VEL_MAX)
                else:
                    self.adjust = True
            # step 3: adjust to desired heading   
            else:
                if abs(theta_final_error) > THETA_FINAL_THRESH:
                    if not self.pause_turnL and not self.pause_turnR:
                        theta_dot_cmd = sat(theta_final_error/T_TURN, THETA_DOT_MAX)
                    elif self.pause_turnL:
                        theta_dot_cmd = -0.40
                    elif self.pause_turnR:
                        theta_dot_cmd = 0.40
                else: # close enough to heading and goal pos, stop adjusting!!
                    self.received_goal = False 
                    self.adjust = False      

        msg = Twist()
        msg.linear.x    = v_cmd
        msg.angular.z   = theta_dot_cmd
        self.pubcmdvel.publish(msg)

    # Lidar Scan Message Callback
    def cb_scanmsg(self, scanmsg):
        # This will run in the slowgroup thread.
        samples = np.array(scanmsg.ranges)
        inc = int(len(samples)/8)

        # areas separated
        front = np.round(samples[2*inc:6*inc], 2)
        left = np.round(samples[inc:2*inc], 2)
        right = np.round(samples[6*inc:7*inc], 2)

        # Ignore erroneous readings
        front_indices = np.where(front < 0.15)[0].tolist() + np.where(front > 12.0 )[0].tolist()
        left_indices = np.where(left < 0.15)[0].tolist() + np.where(left > 12.0 )[0].tolist()
        right_indices = np.where(right < 0.15)[0].tolist() + np.where(right > 12.0 )[0].tolist()

        front = np.delete(front, front_indices)
        left = np.delete(left, left_indices)
        right = np.delete(right, right_indices)

        # flags
        self.pause_turnL = False
        self.pause_turnR = False
        self.pause_forward = False

        alpha = np.arange(scanmsg.angle_min, scanmsg.angle_max, scanmsg.angle_increment)
        r = OBS_RANGE/np.sin(alpha) 
        
        # self.get_logger().info('Angles: %s' % alpha)
        
        # limits for parabola idea
        # r_front = np.delete(r[inc:3*inc], front_indices)
        # r_left = np.delete(r[int(len(samples)/6):inc], left_indices)
        # r_right = np.delete(r[3*inc:11*int(len(samples)/6)], right_indices)

        # # where minimum r is measured
        # idx_min_front = np.argmin(front)
        # idx_min_left = np.argmin(left)
        # idx_min_right = np.argmin(right)

        # identifying flags
        # if np.min(front) < abs(r_front[idx_min_front]):
        if np.min(front) < OBS_RANGE:
            self.get_logger().info("Don't drive forward!")
            self.pause_forward = True 
        # if np.min(left) < abs(r_left[idx_min_left]):
        if np.min(left) < OBS_RANGE:
            self.get_logger().info("Don't turn left!")
            self.pause_turnL = True
        # if np.min(right) < abs(r_right[idx_min_right]):
        if np.min(right) < OBS_RANGE:
            self.get_logger().info("Don't turn right!")
            self.pause_turnR = True
        
#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = AutoDriveNode('autodrive')

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # Spin the node until interrupted.
    try:
        executor.spin()
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
