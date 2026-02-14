#!/usr/bin/env python3
#
#   Node:       /autodrive
#   Publish:    /cmd_vel                geometry_msgs/Twist
#   Subscribe:  /odom                   nav_msgs/Odometry
#               /goal_pose              geometry_msgs/PoseStamped
#               /path                   nav_msgs/Path
#
#
import rclpy
import smbus
import traceback
import time
import tf2_ros

from math import pi, atan2, sqrt, cos
import numpy as np


from shared169.planartransform  import PlanarTransform

from rclpy.time                 import Time, Duration
from rclpy.node                 import Node
from rclpy.executors            import MultiThreadedExecutor
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg          import Point, Quaternion, Twist, PoseStamped 
from nav_msgs.msg               import Odometry, Path
from sensor_msgs.msg            import LaserScan   
from std_msgs.msg               import Bool    


THETA_DOT_MAX = 10.0
VEL_MAX = 0.25 #8.0 #10.0  # rad/s
#T_DRIVE = 8.0      # 2.25
T_TURN = 1.15
SERVORATE = 200
OBS_FRONT_RANGE = 0.2 #0.20
OBS_SIDE_RANGE = 0.16
LIDAR_INC = 2*pi/1080
THETA_FINAL_THRESH = pi/8
THETA_TARGET_THRESH = 0.7
DIST_THRESH = 0.10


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
        # self.cmdvel  = [0.0, 0.0]
        # self.cmdtime = [self.get_clock().now(), self.get_clock().now()]
        self.v_cmd = 0.0
        self.theta_dot_cmd = 0.0  
        
        # Initialize any other state variables.
        self.curr_pos_x = 0.0
        self.curr_pos_y = 0.0
        self.last_pos_x = 0.0
        self.last_pos_y = 0.0
        self.curr_theta = 0.0
        self.last_theta = 0.0
        self.goal_pos_x = 0.0
        self.goal_pos_y = 0.0
        self.goal_theta = 0.0
        self.next_pt_pos_x = 0.0
        self.next_pt_pos_y = 0.0
        self.next_pt_theta = 0.0
        self.vel_still = 0
        self.stuck_counter = 0
        self.stuck_flag = False
        self.pathpts = []
        self.counter = 0
        self.pop = 0

        self.T_DRIVE = 2.0
        self.closest_front = 0.0
        self.closest_left = 0.0
        self.closest_right = 0.0
        self.min_left = 0.0
        self.min_right = 0.0
        self.pt_in_map = None
        self.next_pt_in_map = None

        # Flags
        self.received_goal = False
        self.done_path_pt = False
        self.adjust = False
        self.pause_forward = False
        self.pause_turnL = False
        self.pause_turnR = False
        self.spinning = False
        self.last_spin = False
        self.trig_replan = False
        self.skip_pt = False

        self.trig_replan = False

        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()

        # Create the publishers for the vehicle velocity commands
        self.pubcmdvel = self.create_publisher(Twist, 'cmd_vel', 10)

        # Create the publishers for the vehicle being stuck
        self.pubstuck = self.create_publisher(Bool, 'stuck', 10)

        # Create the publishers for the vehicle being done with its goal
        self.pubgoaldone = self.create_publisher(Bool, 'goal_done', 10)

        # Create the publishers for the vehicle is spinning
        self.pubspin = self.create_publisher(Bool, 'spin', 10)

        # Create a subscriber to listen to current position and orientation
        self.subodom = self.create_subscription(
            Odometry, 'odom', self.cb_odom, 10, callback_group=fastgroup)
        
        # Create a subscriber to listen to incoming goal position and orientation
        # self.subgoal = self.create_subscription(
        #     PoseStamped, 'goal_pose', self.cb_goal, 10)

        self.subscan = self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)
        
        self.subpath = self.create_subscription(
            Path, 'path', self.cb_path, 1)
        
        self.subreplan = self.create_subscription(
            Bool, 'trigger_replan', self.cb_trig_replan, 10)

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

    def dist(self, x1, y1, x2, y2):
        return np.sqrt((x1 - x2)**2 + (y1 - y2)**2)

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
        pt = PlanarTransform(msg.pose.position.x, msg.pose.position.y, msg.pose.orientation.z, msg.pose.orientation.w)
        pt3 = parent2child * pt
        self.goal_pos_x = pt3.x()
        self.goal_pos_y = pt3.y()
        self.goal_theta = pt3.theta()
    
    def cb_trig_replan(self, msg):
        self.trig_replan = True

    # Current position and orientation subscription callback
    def cb_odom(self, msg):
        now = self.get_clock().now()
        self.last_dt = self.dt
        self.dt  = (now - self.lastnow).nanoseconds * 1e-9

        self.last_pos_x = self.curr_pos_x
        self.last_pos_y = self.curr_pos_y
        self.last_theta = self.curr_theta
        
        # current position
        self.curr_pos_x = msg.pose.pose.position.x
        self.curr_pos_y = msg.pose.pose.position.y
        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w
        self.curr_theta = 2 * atan2(z,w)
        
        stuck = Bool()
        stuck.data = False

        self.last_spin = self.spinning
        spinning = Bool()

        self.skip_pt = False

        self.T_DRIVE = 4.0

        # initialize cmds
        # self.v_cmd = 0.0
        # self.theta_dot_cmd = 0.0        

        #self.get_logger().info(f"last dt: {self.last_dt}, dt: {self.dt}")
        #self.get_logger().info(f"received goal?: {self.received_goal}")
        #self.get_logger().info(f"path length: {len(self.pathpts)}")
        if self.last_dt < self.dt and len(self.pathpts) > 0 and not self.received_goal: # check to see if a new goal has been published
            #self.get_logger().info(f"received path {len(self.pathpts)}")
            pt = self.pathpts.pop(0)
            if len(self.pathpts) != 0:
                next_pt = self.pathpts[0]
            #self.get_logger().info(f"popped pt: {pt}")
            try:
                tfmsg = self.tfBuffer.lookup_transform('odom', 'map', Time())
            except tf2_ros.TransformException as ex:
                # Warn if unable to get and abort the callback.
                self.get_logger().warn("Callback unable to get TF '%s' to '%s'" %
                                    ('odom', 'map'))
                self.get_logger().warn("Exception: %s" % str(ex))
                return

            # For ease of processing, convert into a planar transform
            odom2map = PlanarTransform.fromTransform(tfmsg.transform)
            self.pt_in_map = PlanarTransform(pt.pose.position.x, pt.pose.position.y, pt.pose.orientation.z, pt.pose.orientation.w)
        
            pt_in_odom = odom2map * self.pt_in_map
            #self.get_logger().info(f"popped pt: {pt_in_odom}")
            self.goal_pos_x = pt_in_odom.x()
            self.goal_pos_y = pt_in_odom.y()
            self.goal_theta = pt_in_odom.theta()

            self.received_goal = True

            if len(self.pathpts) != 0:
                self.next_pt_in_map = PlanarTransform(next_pt.pose.position.x, next_pt.pose.position.x, next_pt.pose.orientation.z, next_pt.pose.orientation.w)
                next_pt_in_odom = odom2map * self.next_pt_in_map
                self.next_pt_pos_x = next_pt_in_odom.x()
                self.next_pt_pos_y = next_pt_in_odom.y()
                self.next_pt_theta = next_pt_in_odom.theta()


            self.counter += 1
            self.pop += 1

        # self.get_logger().info(f"Pop Count: {self.pop}")

        # self.get_logger().info(f'f{self.pause_forward} l{self.pause_turnL} r{self.pause_turnR}')

        # if self.pause_forward == True and not self.pause_turnL and not self.pause_turnR:
        #     self.get_logger().info("Don't drive forward")
        #     self.v_cmd = 0.0
        #     self.theta_dot_cmd = 0.0

        #     msg = Twist()
        #     msg.linear.x    = self.v_cmd
        #     msg.angular.z   = self.theta_dot_cmd
        #     self.pubcmdvel.publish(msg)
        #     self.spinning = False
        #     return
            

        if self.trig_replan and self.pop == 1:
            self.skip_pt = True
        
        if self.trig_replan and self.pause_forward and self.pop == 1:
            self.v_cmd = 0.0
            self.theta_dot_cmd = np.sign(self.goal_theta) * 0.40

            msg = Twist()
            msg.linear.x    = self.v_cmd
            msg.angular.z   = self.theta_dot_cmd
            self.pubcmdvel.publish(msg)
            
            self.spinning = True

            return
        
        # if self.dist(self.goal_pos_x, self.goal_pos_y, self.next_pt_pos_x, self.next_pt_pos_y) >= 0.75 and len(self.pathpts) != 0:
        #     self.T_DRIVE = 15.0
        #     self.get_logger().info("Slow down!!")
            

        #self.get_logger().info(f"stuck flag: {self.stuck_flag}")
        # self.get_logger().info(f"Diff in position {self.last_pos_x-self.curr_pos_x}, {self.last_pos_y-self.curr_pos_y}, {len(self.pathpts)}, {self.received_goal} {self.stuck_counter}")

        #self.get_logger().info(f"dist: {self.dist(self.last_pos_x, self.last_pos_y, self.curr_pos_x, self.curr_pos_y)} and {self.received_goal}")
        #self.get_logger().info(f"v_cmd: {self.v_cmd}")
        if self.dist(self.last_pos_x, self.last_pos_y, self.curr_pos_x, self.curr_pos_y) <= 0.0005 and self.received_goal and \
        abs(self.last_theta - self.curr_theta) <= 0.0005 and not self.skip_pt: #and self.pop != 1:
            self.stuck_counter += 1
            if self.stuck_counter == 500:
                self.get_logger().info('STUCK!!!!!!')
                stuck.data = True
                self.stuck_counter = 0
                self.stuck_flag = True
                self.v_cmd = 0.0
                self.theta_dot_cmd = 0.0     
                self.received_goal = True
        
        if self.received_goal and not self.stuck_flag: # goal given
            #self.get_logger().info("moving")
            theta_target = atan2(self.goal_pos_y - self.curr_pos_y, self.goal_pos_x - self.curr_pos_x)
            theta_error = wrap(theta_target - self.curr_theta, 2*pi)
            d = sqrt((self.goal_pos_x - self.curr_pos_x)**2 + (self.goal_pos_y - self.curr_pos_y)**2)
            theta_final_error = wrap(self.goal_theta - self.curr_theta, 2*pi)
            
            if d < 0.10 and len(self.pathpts) > 0:
                self.lastnow = self.get_clock().now()
                #self.get_logger().info('Waypoints too close')
                self.v_cmd = 0.0
                self.theta_dot_cmd = 0.0
                self.received_goal = False
                self.adjust = False                
            
            # step 1: rotate
            else:
                if not self.adjust:
                    if abs(theta_error) > THETA_TARGET_THRESH and d > 0.10: # too far from heading
                        if not self.pause_turnL and not self.pause_turnR:
                            self.get_logger().info('Incorrect heading - can turn freely')
                            self.theta_dot_cmd = sat(theta_error/T_TURN, THETA_DOT_MAX)
                            self.v_cmd = 0.0
                            self.spinning = True
                        elif self.pause_turnL and self.pop != 1:
                            self.get_logger().info('Incorrect heading - can turn right')
                            self.theta_dot_cmd = -0.25
                            self.v_cmd = 0.0
                            self.spinning = True
                        elif self.pause_turnR and self.pop != 1:
                            self.get_logger().info('Incorrect heading - can turn left')
                            self.theta_dot_cmd = 0.25
                            self.v_cmd = 0.0
                            self.spinning = True
                        elif self.pause_turnR and self.pause_turnL and self.pop != 1:
                            self.theta_dot_cmd = 0.0
                            self.v_cmd = 0.0
                            self.spinning = False
                            #self.get_logger().info('Incorrect heading - cant turn either')
                    # step 2: drive  
                    elif d > DIST_THRESH and abs(theta_error) < THETA_TARGET_THRESH: # too far from goal pos
                        #self.get_logger().info('Case 2')
                        self.get_logger().info(f'f{self.pause_forward} l{self.pause_turnL} r{self.pause_turnR}')
                        self.spinning = False
                        if not self.pause_forward:
                            self.v_cmd = sat((d/self.T_DRIVE) * cos(theta_error), VEL_MAX)
                            self.theta_dot_cmd = sat(theta_error/T_TURN, THETA_DOT_MAX)
                            self.spinning = False
                        elif self.pause_forward and self.pause_turnL:
                            self.v_cmd = 0.0
                            self.theta_dot_cmd = -0.50
                            self.spinning = True
                        elif self.pause_forward and self.pause_turnR:
                            self.v_cmd = 0.0
                            self.theta_dot_cmd = 0.50
                            self.spinning = True
                        elif self.pause_forward:
                            self.get_logger().info("STOPP PLSSS")
                            self.v_cmd = 0.0
                            self.theta_dot_cmd = 0.0
                    else:
                        self.spinning = False
                        self.adjust = True
                        # self.get_logger().info('Close to goal')
                # step 3: adjust to desired heading   
                else:
                    # self.get_logger().info(f"self.pathpts len {len(self.pathpts)}")
                    # if abs(theta_final_error) > THETA_FINAL_THRESH and len(self.pathpts) == 0:
                    #     #self.get_logger().info('Heading not close')
                    #     if not self.pause_turnL and not self.pause_turnR:
                    #         self.theta_dot_cmd = sat(theta_final_error/T_TURN, THETA_DOT_MAX)
                    #         self.v_cmd = 0.0
                    #     elif self.pause_turnL:
                    #         self.theta_dot_cmd = -0.50
                    #         self.v_cmd = 0.0
                    #     elif self.pause_turnR:
                    #         self.theta_dot_cmd = 0.50
                    #         self.v_cmd = 0.0
                    #     self.spinning = True
                    # # elif len(self.pathpts) > 0:
                    # #     self.adjust = False
                    # else: # close enough to heading and goal pos, stop adjusting!!
                    if len(self.pathpts) == 0:
                        self.get_logger().info('Got to goal')
                        self.trig_replan = False
                        #goal_done = Bool()
                        #goal_done.data = True
                        #self.pubgoaldone.publish(goal_done)
                    self.v_cmd = 0.0
                    self.theta_dot_cmd = 0.0
                    self.spinning = False
                    self.received_goal = False 
                    self.adjust = False    
                    self.lastnow = self.get_clock().now()  
                            
                #self.get_logger().info(f"last dt: {self.last_dt}, dt: {self.dt}")
        #self.get_logger().info(f'self.v_cmd {self.v_cmd}')

        msg = Twist()
        msg.linear.x    = self.v_cmd
        msg.angular.z   = self.theta_dot_cmd
        self.pubcmdvel.publish(msg)

        self.pubstuck.publish(stuck)
        #if self.spinning == True and self.last_spin != True:
        spinning.data = self.spinning
        self.pubspin.publish(spinning)
        #if self.spinning == False and self.last_spin != False:
        # spinning.data = self.spinning
        # self.pubspin.publish(spinning)

        #self.stuck_flag = False

    def cb_path(self, msg):
        now = self.get_clock().now()
        self.lastnow = now
        self.pathpts = msg.poses 
        self.stuck_flag = False
        self.received_goal = False
        self.pop = 0

    # Lidar Scan Message Callback
    def cb_scanmsg(self, scanmsg):
        # This will run in the slowgroup thread.
        samples = np.array(scanmsg.ranges)
        inc = int(len(samples)/8)

        # areas separated
        front = np.round(samples[3*inc:5*inc], 2)
        left = np.round(samples[inc:3*inc], 2)
        #left = np.round(samples[inc:7*int(len(samples)/16)])
        right = np.round(samples[5*inc:7*inc], 2)
        #right = np.round(samples[9*int(len(samples)/16):7*inc])

        # flags
        # self.pause_turnL = False
        # self.pause_turnR = False
        # self.pause_forward = False

        alpha = np.arange(scanmsg.angle_min, scanmsg.angle_max, scanmsg.angle_increment)
        # r_side = OBS_SIDE_RANGE/np.cos(alpha)
        # r_front = OBS_FRONT_RANGE/np.sin(alpha)
        
        # self.get_logger().info('Angles: %s' % alpha)
        
        # limits for rectangle
        # r_front = np.delete(r_front[3*inc:5*inc], front_indices)
        # r_left = np.delete(r_side[inc:3*inc], left_indices)
        # r_right = np.delete(r_side[5*inc:7*inc], right_indices)

        # angles
        # a_front = np.delete(alpha[3*inc:5*inc], front_indices)
        # a_left = np.delete(alpha[inc:3*inc], left_indices)
        # a_right = np.delete(alpha[5*inc:7*inc], right_indices)

        a_front = np.round(alpha[3*inc:5*inc], 2)
        a_left = np.round(alpha[inc:3*inc], 2)
        #a_left = np.round(alpha[inc:7*int(len(samples)/16)], 2)
        a_right = np.round(alpha[5*inc:7*inc], 2)
        #a_right = np.round(alpha[9*int(len(samples)/16):7*inc], 2)

        # where minimum r is measured
        # idx_min_front = np.argmin(front)
        # idx_min_left = np.argmin(left)
        # idx_min_right = np.argmin(right)

        y_front = front*np.cos(a_front)
        x_left = left*np.sin(a_left)
        x_right = right*np.sin(a_right)


        # Ignore erroneous readings
        front_indices = np.where(abs(y_front) < 0.15)[0].tolist() + np.where(abs(y_front) > 12.0 )[0].tolist()
        left_indices = np.where(abs(x_left) < 0.15)[0].tolist() + np.where(abs(x_left) > 12.0 )[0].tolist()
        right_indices = np.where(abs(x_right) < 0.15)[0].tolist() + np.where(abs(x_right) > 12.0 )[0].tolist()

        #self.get_logger().info(f"x_right:  {right_indices}")

        y_front = np.delete(y_front, front_indices)
        x_left = np.delete(x_left, left_indices)
        x_right = np.delete(x_right, right_indices)


        a_front = np.delete(a_front, front_indices)
        a_left = np.delete(a_left, left_indices)
        a_right = np.delete(a_right, right_indices)
        
        obs_front = OBS_FRONT_RANGE*np.cos(a_front)
        obs_side_left = OBS_SIDE_RANGE*np.sin(a_left)
        obs_side_right = OBS_SIDE_RANGE*np.sin(a_right)

        # self.closest_front = np.min(abs(y_front))
        # self.closest_left = np.min(abs(x_left))
        # self.closest_right = np.min(abs(x_right))

        # self.get_logger().info("Left Reading: %s" % str(np.min(abs(x_left))))
        # self.get_logger().info("Right Reading: %s" % str(np.min(abs(x_right))))

        # identifying flags
        # if np.min(front) < abs(r_front[idx_min_front]):
        # self.get_logger().info(f"len front {len(y_front)}")
        if len(y_front) > 0:
            y_argmin = np.argmin(abs(y_front))
            #self.get_logger().info(f'cond {np.min(abs(y_front)) < self.obs_front_range()}, {self.obs_front_range()}')
            # if np.min(abs(y_front)) < self.obs_front_range():
            # self.get_logger().info(f'fwd cond: {np.min(abs(y_front))} {obs_front[y_argmin]}')
            if np.min(abs(y_front)) < 0.18:
                self.pause_forward = True
                self.v_cmd = 0.0
                self.get_logger().info(f"Don't drive forward! {np.min(abs(y_front))}")
                # self.get_logger().info(f"Don't drive forward! {np.min(abs(y_front))} {obs_front[y_argmin]}")

                msg = Twist()
                msg.linear.x    = self.v_cmd
                msg.angular.z   = self.theta_dot_cmd
                self.pubcmdvel.publish(msg)

                self.spinning = self.theta_dot_cmd > 0
            else: 
                # self.get_logger().info(f"fwd False")
                self.pause_forward = False
        # if np.min(left) < abs(r_left[idx_min_left]):
        if len(x_left) > 0:
            x_argmin = np.argmin(abs(x_left))
            self.min_left = np.min(abs(x_left))
            #self.get_logger().info(f"Left Reading: {np.min(abs(x_left))}")
            if np.min(abs(x_left)) < OBS_SIDE_RANGE:
                #self.get_logger().info(f"Don't turn left! {np.min(abs(x_left))}")
                self.pause_turnL = True
            else:
                self.pause_turnL = False
        # if np.min(right) < abs(r_right[idx_min_right]):
        #self.get_logger().info(f"Right Reading: {np.min(abs(x_right))}")
        if len(x_right) > 0:
            x_argmin = np.argmin(abs(x_right))
            self.min_right = np.min(abs(x_right))
            if np.min(abs(x_right)) < OBS_SIDE_RANGE:
                #self.get_logger().info(f"Don't turn right! {np.min(abs(x_right))}")
                self.pause_turnR = True
            else: 
                self.pause_turnR = False
        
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
