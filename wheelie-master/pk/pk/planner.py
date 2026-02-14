#!/usr/bin/env python3
#
#   planner.py
#
#
#   Planner node. 
#
#   Node:           /planner
#   Subscribe:      /map                nav_msgs/OccupancyGrid
#                   /planner_goal_pose  geometry_msgs/PoseStamped
#                   /initialpose        geometry_msgs/PosewithCovarianceStamped
#   Publish:        /path               nav_msgs/Path
#
import rclpy
import traceback
import tf2_ros
import time
import numpy as np
from math import pi, atan2, ceil
import random

from rclpy.node         import Node
from tf2_ros            import TransformBroadcaster
from geometry_msgs.msg  import TransformStamped, PoseStamped, PoseWithCovarianceStamped, Vector3, Pose, Point
from std_msgs.msg       import Bool   
from nav_msgs.msg       import Odometry, OccupancyGrid, Path
from sensor_msgs.msg    import JointState
#from pacman_msgs.msg    import BlinkyState, PointWithIDStamped, PowerPelletInfo

from std_msgs.msg               import ColorRGBA
from visualization_msgs.msg     import Marker, MarkerArray
from rclpy.callback_groups      import MutuallyExclusiveCallbackGroup

from shared169.planartransform  import PlanarTransform
from rclpy.time                 import Time

from rclpy.qos                  import QoSProfile, DurabilityPolicy
from tf2_ros                    import TransformBroadcaster
from sensor_msgs.msg            import LaserScan  

#
#   Constants
#
WALLTHRESHOLD = 50
WALLCLEARANCE = 0.20
INTERMEDIATEBOUND = 0.10
STEPSIZE = 0.05
THETABOUND = 0.40
LFREE = -3
LOCCUPIED = 15
ANGLETHRESH = pi/6
SMAX = 5000

#
#   Planner Node Class
#
class PlannerNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        self.initial_planner_pose_pos_x = 0.0
        self.initial_planner_pose_pos_y = 0.0
        self.initial_planner_pose_theta = 0.0
        self.initial_pose = self.createPoseStamped(self.initial_planner_pose_pos_x, 
                                                   self.initial_planner_pose_pos_y, 
                                                   self.initial_planner_pose_theta)

        self.planner_goal_pos_x = 0.0
        self.planner_goal_pos_y = 0.0
        self.planner_goal_pos_theta = 0.0

        self.goal_node = None

        self.curr_pos_x = 0.0
        self.curr_pos_y = 0.0
        self.curr_theta = 0.0
        self.curr_pose = self.createPoseStamped(self.curr_pos_x, 
                                                self.curr_pos_y, 
                                                self.curr_theta)

        self.nearestwallpts = None
        self.nearestwallpts_added_obst = None
        self.data_array = None
        self.width = 0.0
        self.height = 0.0
        self.res = 0.0
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.og_pos_x = 0.0
        self.og_pos_y = 0.0
        self.replanning = False
        self.replan_counter = 0
        self.dynamic_obs_map = None
        self.dynamic_obs_map_data_array = []
        self.obst_replan_counter = 0
        self.new_map = False
        self.counter = 0
        self.keep_goal = False
        self.triggered_replan = False
        # self.og_check_free = np.ones((200, 200), dtype=int)
        # self.check_free = np.ones((200, 200), dtype=int)
        # self.grid_in_map = np.zeros((200, 200, 2), dtype=float)

        self.og_check_free = []
        self.check_free = []
        self.grid_in_map = []

        self.added_obstacles = []
        self.stuck = False

        # Initialize the transform broadcaster
        self.tfbroadcaster = TransformBroadcaster(self)

        # Create a subscriber to listen to incoming planner goal pose estimate position and orientation
        self.subgoal = self.create_subscription(
            PoseStamped, 'planner_goal_pose', self.cb_planner_goal_pose, 10)

        # Create a subscriber to listen to incoming pose estimate position and orientation
        # self.subpose = self.create_subscription(
        #     PoseWithCovarianceStamped, 'initialpose', self.cb_pose_estimate, 10)
        
        self.substuck = self.create_subscription(
            Bool, 'stuck', self.cb_stuck, 10)
        
        self.subgoaldone = self.create_subscription(
            Bool, 'goal_done', self.cb_goal_done, 10)
        
        self.pubmarker = self.create_publisher(
            MarkerArray, '/visualization_marker_array', 1)
        
        self.pubpath = self.create_publisher(
            Path, '/path', 1)
        
        self.pubreplan = self.create_publisher(
            PoseStamped, '/planner_goal_pose', 1)
        
        self.pubtrig = self.create_publisher(
            Bool, '/trigger_replan', 1)
        

        # Create a subscriber for the map data.  Note this topic uses
        # a quality of service with durability TRANSIENT_LOCAL
        # allowing new subscribers to get the last sent message.
        quality = QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             depth=1)
        self.create_subscription(
            OccupancyGrid, '/map', self.cb_mapmsg, quality)
        
        self.puboccgrid = self.create_publisher(
            OccupancyGrid, '/occupancy_grid', quality)
        
        self.subscan = self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1)
        
        # Create a TF2 listener.  The listener implicitly fills a
        # local TF buffer, so later requests can quickly retrieve the
        # needed transform information.  The buffer is filled via
        # incoming TF message callbacks, so make sure this runs in a
        # seperate thread.
        self.tfBuffer = tf2_ros.Buffer()
        tflisten      = tf2_ros.TransformListener(
        self.tfBuffer, self, spin_thread=True)

        self.map2pose = PlanarTransform.identity() 
        self.map2grid = PlanarTransform.identity()

        self.lastnow = self.get_clock().now()
        self.dt = 0.0

        self.received_map = False

        self.initial_map_counter = 0
    
    def pubpts(self, pts, timestamp = None):
        # Grab a timestamp, if none was passed.
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()

        # Create the marker array.
        markerarraymsg = MarkerArray()

        # Add all the listed planartransforms.
        for (id, pt) in enumerate(pts):
            # Create the marker message.
            markermsg = Marker()
            markermsg.header.stamp    = timestamp
            markermsg.header.frame_id = 'map'
            markermsg.ns     = 'pts'            # Choose an appropriate namespace
            markermsg.id     = id               # Overwrite data with the same ID
            markermsg.action = Marker.ADD
            markermsg.type   = Marker.ARROW
            markermsg.pose   = pt.pose
            markermsg.scale  = Vector3(x=0.1, y=0.03, z=0.03)
            markermsg.color  = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)
            markerarraymsg.markers.append(markermsg)

        # Send the marker array.
        self.pubmarker.publish(markerarraymsg)
    
    def pubpoints(self, points, frame = 'map', timestamp = None):
        # Grab a timestamp, if none was passed.
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()

        # Create the marker message.
        markermsg = Marker()
        markermsg.header.stamp    = timestamp
        markermsg.header.frame_id = frame

        markermsg.ns     = 'points'         # Choose an appropriate namespace
        markermsg.id     = 0                # Overwrite data with the same ID

        markermsg.action = Marker.ADD
        markermsg.type   = Marker.POINTS
        markermsg.pose   = Pose()
        markermsg.scale  = Vector3(x=0.03, y=0.03, z=0.03)
        markermsg.color  = ColorRGBA(r=0.0, g=0.0, b=1.0, a=1.0)

        markermsg.points = []   # For POINTS, draw points at p0, p1, p2, etc.

        for pt in points:
            markermsg.points.append(Point(x=pt[0], y=pt[1], z=0.0))

        # Add the marker message to a marker array (could add more).
        markerarraymsg = MarkerArray()
        markerarraymsg.markers.append(markermsg)

        # Send the marker array.
        self.pubmarker.publish(markerarraymsg)

    def createOccupancy(self):
        if not self.replanning:
            initial_map = np.ones((self.height, self.width), dtype=int)
            self.check_free = np.ones((self.height, self.width), dtype=int)
            self.grid = np.ones((self.height, self.width, 2), dtype=int)
            self.grid_in_map = np.zeros((self.height, self.width, 2), dtype=float)
            for v in range(self.height):
                for u in range(self.width):
                    x_cart = float(self.origin_x + self.res*float(u))
                    y_cart = float(self.origin_y + self.res*float(v))
                    self.grid_in_map[v,u] = np.array((x_cart, y_cart))
                    self.grid[v, u] = np.array([v, u])
                    dist = np.sqrt((self.nearestwallpts[v,u][0] - x_cart)**2 + (self.nearestwallpts[v,u][1] - y_cart)**2)
                    if dist < WALLCLEARANCE:
                        self.check_free[v,u] = 0
                        initial_map[v,u] = 0
            if self.initial_map_counter == 0:
                self.get_logger().info("Initial obstacle map!")
                self.og_check_free = initial_map
            self.initial_map_counter += 1
            # occupiedpts = np.zeros((0,2))
            # for v in range(0, self.height):
            #     for u in range(0, self.width):
            #         if self.check_free[v,u] == 0:
            #             occupiedpts = np.vstack([occupiedpts, np.array([self.grid_in_map[v,u][0], self.grid_in_map[v,u][1]])])
        else:
            if len(self.added_obstacles) != 0:
                dist_away = self.grid_in_map - np.array([self.og_pos_x, self.og_pos_y])
                dist_sq = np.sum(dist_away**2, axis=2) 
                dist_square = np.sqrt(dist_sq)
                mask = dist_square <= 0.30
                for xy in self.grid_in_map[mask]:
                    idx = np.where((self.grid_in_map == xy).all(axis=2))
                    self.check_free[idx] = np.copy(self.og_check_free[idx])
                #self.check_free = np.copy(self.og_check_free)
                for (x,y) in self.added_obstacles:
                    diff = self.grid_in_map - np.array([x, y])
                    dist_sq = np.sum(diff**2, axis=2)   
                    min_vu = np.unravel_index(np.argmin(dist_sq), dist_sq.shape)
                    #self.get_logger().info(f"adding obstacles {(x, y)} vu {self.grid_in_map[min_vu]}")
                    self.check_free[min_vu] = 0
                    dist_away = self.grid_in_map - self.grid_in_map[min_vu]
                    dist_sq = np.sum(dist_away**2, axis=2) 
                    dist_square = np.sqrt(dist_sq)
                    mask = dist_square <= WALLCLEARANCE
                    for xy in self.grid_in_map[mask]:
                        idx = np.where((self.grid_in_map == xy).all(axis=2))
                        self.check_free[idx] = 0
                    # self.check_free = [self.check_free[vu]=0 for vu in self.grid_in_map[mask]]
                    # new_list = [expression for item in iterable if condition]

            self.replanning = False
            self.counter = 0
            self.added_obstacles = []
            self.dynamic_obs_map_data_array = self.data_array

        occupiedpts = np.zeros((0,2))
        for v in range(0, self.height):
            for u in range(0, self.width):
                if self.check_free[v,u] == 0:
                    occupiedpts = np.vstack([occupiedpts, np.array([self.grid_in_map[v,u][0], self.grid_in_map[v,u][1]])])
        self.pubpoints(points=occupiedpts)

    def isFree(self, node):
        pt_x = node.pose.position.x
        pt_y = node.pose.position.y
        z = node.pose.orientation.z
        w = node.pose.orientation.w
        pt_theta = 2 * atan2(z,w)

        shift_x = pt_x + 0.07*np.cos(pt_theta)
        shift_y = pt_y + 0.07*np.sin(pt_theta)

        diff = self.grid_in_map - np.array([shift_x, shift_y])  # shape (200, 200, 2)
        dist_sq = np.sum(diff**2, axis=2)  # shape (200, 200)
        min_vu = np.unravel_index(np.argmin(dist_sq), dist_sq.shape)

        if self.check_free[min_vu] == True:
            #self.get_logger().info("Point is not occupied")
            return True
        else:
            #self.get_logger().info("Point is occupied")
            return False
    
    def freeWheelie(self, node):
        base_x = node.pose.position.x
        base_y = node.pose.position.y
        z = node.pose.orientation.z
        w = node.pose.orientation.w
        base_orientation = 2 * atan2(z,w)
        #shift_y = base_y - 0.07
        shift_x = base_x + 0.07*np.cos(base_orientation)
        shift_y = base_y + 0.07*np.sin(base_orientation)
        # 
        for v in range(self.height):
            for u in range(self.width):
                dist = np.sqrt((self.grid_in_map[v,u][0] - shift_x)**2 + (self.grid_in_map[v,u][1] - shift_y)**2)
                if dist <= 0.16:
                    self.check_free[v,u] = 1
                    #self.get_logger().info(f"location: {self.grid_in_map[v,u]}")

    
    def nearestwallpt(self, u, v, wallpts):
            x_cart = float(self.origin_x + self.res*float(u))
            y_cart = float(self.origin_y + self.res*float(v))
            return wallpts[np.argmin(np.sum((np.array([x_cart, y_cart]) - wallpts)**2, axis=1))]
    
    def doesConnect(self, node1, node2):
        x1 = node1.pose.position.x
        y1 = node1.pose.position.y
        
        x2 = node2.pose.position.x
        y2 = node2.pose.position.y
     
        return self.dist(x1, y1, x2, y2) < INTERMEDIATEBOUND
    
    def createPoseStamped(self, x, y, theta):
        node = PoseStamped()
        node.header.frame_id = 'map'
        node.pose.position.x = x
        node.pose.position.y = y
        node.pose.orientation.z = np.sin(theta/2)
        node.pose.orientation.w = np.cos(theta/2)
        return node
    
    def dist(self, x1, y1, x2, y2):
        return np.sqrt((x1 - x2)**2 + (y1 - y2)**2)
    
    def wrap(self, angle, fullrange):
        return angle - fullrange * round(angle/fullrange)

    def reject(self, node1, node2):
        x1 = node1.pose.position.x
        y1 = node1.pose.position.y
        x2 = node2.pose.position.x
        y2 = node2.pose.position.y

        lin_num = round(self.dist(x1, y1, x2, y2) / 0.05)
        xpts = np.linspace(x1, x2, num=lin_num)
        ypts = np.linspace(y1, y2, num=lin_num)

        for (x,y) in zip(xpts, ypts):
            node = self.createPoseStamped(x, y, 0.0)
            if not self.isFree(node):
                return False
        return True
    
    def create_free_indices(self, grid, grid2):
        self.free_indices = []
        for v in range(self.height):
            for u in range(self.width):
                if grid[v, u] == 1 and grid2[v,u] != -1:
                    x = self.grid_in_map[v,u][0]
                    y = self.grid_in_map[v,u][1]
                    self.free_indices.append((x, y))

    def brain(self, list):
        goal = random.choice(list)
        # diff = self.nearestwallpts - np.array([goal[0], goal[1]])  # shape (200, 200, 2)
        # dist_sq = np.sum(diff**2, axis=2)  # shape (200, 200)
        # min_vu = np.unravel_index(np.argmin(dist_sq), dist_sq.shape)
    
        # # nearestpt = self.nearestwallpts[min_vu]

        # # self.get_logger().info(f"Nearest wall point of goal: {nearestpt[0]}, {nearestpt[1]}")
        try:
            map2base_tfmsg = self.tfBuffer.lookup_transform("map", "base", Time())
        except tf2_ros.TransformException as ex:
            # Warn if unable to get and abort the callback.
            self.get_logger().warn("Callback unable to get TF '%s' to '%s'" %
                                    ('map', "base"))
            self.get_logger().warn("Exception: %s" % str(ex))
            return
        map2base = PlanarTransform.fromTransform(map2base_tfmsg.transform)

        cur_pos_x = map2base.x()
        cur_pos_y = map2base.y()

        while self.dist(goal[0], goal[1], cur_pos_x, cur_pos_y) < 1.0:
            goal = random.choice(list)

        return goal

    def bezier(self, p0, p1, p2, p3, t):
        return (1-t)**3 * p0 + 3 * (1-t)**2 * t * p1 + 3 * (1-t) * t**2 * p2 + t**3 * p3

    def curvature_of_cubic(self, P0, P1, P2, P3, t=0.5):
        # first deriv B'(t):
        term1 = 3 * (1 - t)**2 * (P1 - P0)
        term2 = 6 * (1 - t) * t * (P2 - P1)
        term3 = 3 * t**2 * (P3 - P2)
        Bp = term1 + term2 + term3

        # second deriv B''(t):
        term4 = 6 * (1 - t) * (P2 - 2*P1 + P0)
        term5 = 6 * t * (P3 - 2*P2 + P1)
        Bpp = term4 + term5

        # 2D cross product magnitude
        num = abs(Bp[0] * Bpp[1] - Bp[1] * Bpp[0])
        den = np.linalg.norm(Bp)**3
        if den < 1e-8:
            return 0.0
        return num / den
    
    def PostProcess(self, path):
        i = 0
        # prune        
        while (i < len(path)-2):
            if self.reject(path[i], path[i+2]):
                path.pop(i+1)
            else:
                i = i+1
        
        # smooth
        bezier_path = [path[0]]
        l = 1
        while (l < len(path)-3):
            p0 = np.array([path[l].pose.position.x, path[l].pose.position.y])
            p1 = np.array([path[l+1].pose.position.x, path[l+1].pose.position.y])
            p2 = np.array([path[l+2].pose.position.x, path[l+2].pose.position.y])
            p3 = np.array([path[l+3].pose.position.x, path[l+3].pose.position.y])
           
            kappa_mid = self.curvature_of_cubic(p0, p1, p2, p3, t=0.5)
            Kmax = 0.75           # gain to scale curvature to num_points
            num_points = int(ceil(min(max(Kmax * kappa_mid, 2), 20)))

            for i_sample in range(num_points):
                t = i_sample / (num_points - 1)
                # Bezier formula
                B_t = (
                    (1 - t)**3 * p0
                    + 3 * (1 - t)**2 * t * p1
                    + 3 * (1 - t) * t**2 * p2
                    + t**3 * p3
                )
                # compute theta
                prev = bezier_path[-1].pose.position
                dx = prev.x - B_t[0]
                dy = prev.y - B_t[1]
                heading = atan2(dy, dx)

                bezier_pt = self.createPoseStamped(B_t[0], B_t[1], theta=heading)
                if self.isFree(bezier_pt):
                    bezier_path.append(bezier_pt)
            l += 3
        return bezier_path


    # def PostProcess(self, path):
    #     i = 0
    #     while (i < len(path)-3):
    #         start_point = path[i]
    #         end_point = path[i+3]
    #         if self.reject(start_point, end_point): # no obstacle between pts
    #             # path.pop(i+4)
    #             # path.pop(i+3)
    #             path.pop(i+2)
    #             path.pop(i+1)
    #         else:
    #             i = i+1
    #     # if len(path) < 3:
    #     return
    

    # Shutdown
    def shutdown(self):
        # Nothing to do except shut down the node.
        self.destroy_node()

    def cb_pose_estimate(self, msg):
        msgframe = msg.header.frame_id

        # Check ref frame from RVIZ
        # Grab the latest transform (leaving the time as zero = unspecified).
        tfparent = 'map'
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
        map2child = PlanarTransform.fromTransform(tfmsg.transform) 

        # Planar transform of point
        pt = PlanarTransform(msg.pose.pose.position.x, msg.pose.pose.position.y, 
                             msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
        
        self.map2pose = map2child * pt

    
    def cb_planner_goal_pose(self, msg):
        tftime = Time()
        now = self.get_clock().now()
        self.last_dt = self.dt
        self.dt  = (now - self.lastnow).nanoseconds * 1e-9

        msgframe = msg.header.frame_id
    
        try:
            tfmsg = self.tfBuffer.lookup_transform('map', msgframe, tftime)
            map2base_tfmsg = self.tfBuffer.lookup_transform("map", "base", tftime)
        except tf2_ros.TransformException as ex:
            # Warn if unable to get and abort the callback.
            self.get_logger().warn("Callback unable to get TF '%s' to '%s'" %
                                   ('map', "base"))
            self.get_logger().warn("Exception: %s" % str(ex))
            return
        
        # # For ease of processing, convert into a planar transform
        map2child = PlanarTransform.fromTransform(tfmsg.transform)
        map2base = PlanarTransform.fromTransform(map2base_tfmsg.transform)
        goal = PlanarTransform(msg.pose.position.x, msg.pose.position.y, msg.pose.orientation.z, msg.pose.orientation.w)
        map2goal = map2child * goal
        self.planner_goal_pos_x = map2goal.x()
        self.planner_goal_pos_y = map2goal.y()
        self.planner_goal_theta = map2goal.theta()

        self.createOccupancy()

        self.initial_planner_pose_pos_x = map2base.x()
        self.initial_planner_pose_pos_y = map2base.y()
        self.initial_planner_pose_theta = map2base.theta()

        self.goal_node = self.createPoseStamped(self.planner_goal_pos_x, self.planner_goal_pos_y, self.planner_goal_theta)
        self.initial_pose = self.createPoseStamped(self.initial_planner_pose_pos_x, self.initial_planner_pose_pos_y, 
                                                   self.initial_planner_pose_theta)

        if not self.isFree(self.initial_pose):
            self.freeWheelie(self.initial_pose)
            self.get_logger().info("freeing wheelie")
            occupiedpts = np.zeros((0,2))
            for v in range(0, self.height):
                for u in range(0, self.width):
                    if self.check_free[v,u] == 0:
                        occupiedpts = np.vstack([occupiedpts, np.array([self.grid_in_map[v,u][0], self.grid_in_map[v,u][1]])])
            self.pubpoints(points=occupiedpts)
        
        #self.create_free_indices(self.check_free, self.dynamic_obs_map_data_array)
        
        # if not self.keep_goal:
        #     (goal_x, goal_y) = self.brain(self.free_indices)
        #     self.goal_node = self.createPoseStamped(goal_x, goal_y, self.initial_planner_pose_theta)
        #     self.pubpoints(points=np.array([[goal_x, goal_y]]))
        # else:
        #     self.keep_goal = False

        self.get_logger().info(f"Is Goal Free? {self.isFree(self.goal_node)} {self.goal_node}")
        self.get_logger().info(f"Is Wheelie Free? {self.isFree(self.initial_pose)}")

        if not self.isFree(self.goal_node):
            #self.pubreplan.publish(self.goal_node)
            self.get_logger().info("GOAL NOT AVAILABLE!! SEND ANOTHER GOAL")
            #self.keep_goal = False
            return


        path = []
        rrt_tree = [self.initial_pose] 
        rrt_tree_coordinates = np.array([(self.initial_pose.pose.position.x, self.initial_pose.pose.position.y)])

        parent_tree = [None]
        counter = 0
        path_finding = 0
        steps = 0
        while True:
            path_finding += 1
            if counter >= 8:
                if counter == 10:
                    counter = 0
                target_map_x = self.goal_node.pose.position.x
                target_map_y = self.goal_node.pose.position.y
            else:
                rand_grid_x = np.random.uniform(0, self.width)
                rand_grid_y = np.random.uniform(0, self.height)
                target_map_x = self.origin_x + self.res*rand_grid_x
                target_map_y = self.origin_y + self.res*rand_grid_y
            
            target_map_coordinates = np.array([(target_map_x, target_map_y)])
            distances = np.sqrt(np.sum((rrt_tree_coordinates - target_map_coordinates)**2, axis=1))
            index     = np.argmin(distances)
            near_node  = rrt_tree[index]

            theta = atan2(target_map_y - near_node.pose.position.y, target_map_x - near_node.pose.position.x)
            end_x = near_node.pose.position.x + STEPSIZE * np.cos(theta)
            end_y = near_node.pose.position.y + STEPSIZE * np.sin(theta)
            next_node = self.createPoseStamped(end_x, end_y, theta)

            if self.isFree(next_node) and self.doesConnect(next_node, near_node):
                rrt_tree.append(next_node)
                rrt_tree_coordinates = np.append(rrt_tree_coordinates, [(next_node.pose.position.x, next_node.pose.position.y)], axis=0)
                parent_tree.append(near_node)
                if self.dist(next_node.pose.position.x, next_node.pose.position.y, 
                             self.goal_node.pose.position.x, self.goal_node.pose.position.y) <= STEPSIZE:
                    if self.doesConnect(next_node, self.goal_node):
                        self.get_logger().info("FOUND GOAL!!!!!")
                        rrt_tree.append(self.goal_node)
                        parent_tree.append(next_node)
                        break
            counter += 1
            steps += 1

            if (steps >= SMAX):
                print("Aborted after %d steps" % (steps))
                self.get_logger().info("SEND ANOTHER GOAL! THIS GOAL IS NOT REACHABLE")
                return 


        path = [self.goal_node]
        while parent_tree[rrt_tree.index(path[0])] is not None:
            path.insert(0, parent_tree[rrt_tree.index(path[0])])

        #self.get_logger().info("Path Length: %s" % str(len(path)))

        path_published = Path()
        path_published.header.frame_id = 'map'
        path_published.poses = path

        path = self.PostProcess(path)

        self.get_logger().info("Post-Processed Path Length: %s" % str(len(path)))

        self.pubpts(pts=path)
        self.pubpath.publish(path_published)

        if self.triggered_replan == True:
            self.triggered_replan = False
            trigger = Bool()
            trigger.data = True
            self.pubtrig.publish(trigger)
    
    def cb_stuck(self, msg):
        self.stuck = msg.data
        if self.stuck == True:
            self.replanning = True
            if self.new_map:
                #self.get_logger().info(f"Publishing obstacle map!!")
                self.new_map = False
                prev_planner_goal_pose = self.createPoseStamped(self.planner_goal_pos_x,
                                                            self.planner_goal_pos_y,
                                                            self.planner_goal_pos_theta)
                #self.pubreplan.publish(self.goal_node)
                #self.check_free = np.copy(self.og_check_free)
                self.pubreplan.publish(prev_planner_goal_pose)
                self.triggered_replan = True
                self.keep_goal = True

                # occupiedpts = np.zeros((0,2))
                # for v in range(0, self.height):
                #     for u in range(0, self.width):
                #         if self.check_free[v,u] == 0:
                #             occupiedpts = np.vstack([occupiedpts, np.array([self.grid_in_map[v,u][0], self.grid_in_map[v,u][1]])])
                # self.pubpoints(points=occupiedpts)
    
    def cb_goal_done(self, msg):
        self.goal_done = msg.data
        if self.goal_done == True:
            #self.get_logger().info(f"Sending new goal!!")
            #self.pubreplan.publish(self.goal_node)
            self.check_free = np.copy(self.og_check_free)
            self.keep_goal = False
        
    def bresenham(self, start, end):
        (xs, ys) = start
        (xe, ye) = end

        lin_num = round(self.dist(xs, ys, xe, ys) / self.res)
        xpts = np.linspace(xs, xe, num=lin_num)
        ypts = np.linspace(ys, ye, num=lin_num)

        return list(zip(xpts, ypts))
    
    def cb_scanmsg(self, scanmsg):
        try:
            timestamp = scanmsg.header.stamp
        except:
            self.get_logger().error("Ill-formed /scan message!")

        if self.received_map:
            if self.replanning and self.counter == 0:
                self.get_logger().info(f"Replanning? {self.replanning}")
                self.obst_replan_counter += 1

                if self.obst_replan_counter == 1:
                    self.added_obstacles = []
                    self.dynamic_obs_map_data_array = self.data_array

                if self.obst_replan_counter == 5:
                    #self.get_logger().info("Done remaking obstacle map")
                    self.new_map = True
                    self.obst_replan_counter = 0
                    self.counter += 1
                    #self.added_obstacles = np.array(self.added_obstacles)
                    return
                
                try:
                    map2base_tfmsg = self.tfBuffer.lookup_transform("map", "base", Time())
                except tf2_ros.TransformException as ex:
                    # Warn if unable to get and abort the callback.
                    self.get_logger().warn("Callback unable to get TF '%s' to '%s'" %
                                        ('map', "lidar"))
                    self.get_logger().warn("Exception: %s" % str(ex))
                    return
                map2lidar = PlanarTransform.fromTransform(map2base_tfmsg.transform)
                xc = map2lidar.x()
                yc = map2lidar.y()
                self.og_pos_x = xc
                self.og_pos_y = yc
                thetac = map2lidar.theta()
                thetas = np.array(np.arange(scanmsg.angle_min, scanmsg.angle_max, scanmsg.angle_increment))
                for (theta, r) in zip(thetas, scanmsg.ranges):
                    if (r <= scanmsg.range_min or r >= scanmsg.range_max):
                        continue
                    s = np.sin(theta + thetac)
                    c = np.cos(theta + thetac)
                    
                    xe = xc + r * c
                    ye = yc + r * s

                    diff = self.nearestwallpts - np.array([xe, ye])  # shape (200, 200, 2)
                    dist_sq = np.sum(diff**2, axis=2)  # shape (200, 200)
                    min_vu = np.unravel_index(np.argmin(dist_sq), dist_sq.shape)
                
                    nearestpt = self.nearestwallpts[min_vu]
                    dist = np.sqrt((nearestpt[0] - xe)**2 + (nearestpt[1] - ye)**2)
                    
                    if dist > 0.05:
                        diff = self.grid_in_map - np.array([xe, ye]) 
                        dist_sq = np.sum(diff**2, axis=2)
                        min_vu = np.unravel_index(np.argmin(dist_sq), dist_sq.shape)
                        if self.dist(xe, ye, xc, yc) <= 0.30:
                            if self.dynamic_obs_map_data_array[min_vu] != 100:
                                self.dynamic_obs_map_data_array[min_vu] = min(100, int(self.dynamic_obs_map_data_array[min_vu] + LOCCUPIED))
                            if self.grid_in_map[min_vu].tolist() not in self.added_obstacles:
                                self.added_obstacles.append(self.grid_in_map[min_vu].tolist())

                        
                dynamic_obs_data_resize = self.dynamic_obs_map_data_array.reshape(-1)
                obst_map_data = dynamic_obs_data_resize.tolist()
                self.dynamic_obs_map.data = obst_map_data
                self.puboccgrid.publish(self.dynamic_obs_map)
            else:
                self.dynamic_obs_map_data_array = self.data_array

    
    def cb_mapmsg(self, mapmsg):
        # Grab the map info.
        self.width    = int(mapmsg.info.width)
        self.height   = int(mapmsg.info.height)
        self.res      = mapmsg.info.resolution
        self.origin_x = mapmsg.info.origin.position.x
        self.origin_y = mapmsg.info.origin.position.y
        self.map2grid = PlanarTransform.fromPose(mapmsg.info.origin)

        self.data_array = np.array(mapmsg.data)
        self.data_array = self.data_array.reshape((self.height, self.width))

        self.og_check_free = np.ones((self.height, self.width), dtype=int)
        self.check_free = np.ones((self.height, self.width), dtype=int)
        self.grid_in_map = np.zeros((self.height, self.width, 2), dtype=float)

        wallpts = np.zeros((0,2))
        for v in range(0, self.height):
            for u in range(0, self.width):
                if self.data_array[v][u] > WALLTHRESHOLD:
                    pixel_to_map_x = float(self.origin_x + self.res*float(u))
                    pixel_to_map_y = float(self.origin_y + self.res*float(v))
                    adjacent = self.data_array[max(0, v-1):min(self.height, v+2), max(0,u-1):min(self.width, u+2)]
                    if not np.all(adjacent > WALLTHRESHOLD):
                        wallpts = np.vstack([wallpts, np.array([pixel_to_map_x, pixel_to_map_y])])

        self.nearestwallpts = np.zeros((self.height, self.width, 2), dtype=float)     
        for v in range(self.height):
            for u in range(self.width):
                self.nearestwallpts[v,u] = self.nearestwallpt(u,v, wallpts)
        
        self.dynamic_obs_map = OccupancyGrid()
        self.dynamic_obs_map.header.frame_id = 'map'
        self.dynamic_obs_map.info.width = int(self.width)
        self.dynamic_obs_map.info.height = int(self.height)
        self.dynamic_obs_map.info.resolution = float(self.res)
        self.dynamic_obs_map.info.origin.position.x = float(self.origin_x)
        self.dynamic_obs_map.info.origin.position.y = float(self.origin_y)

        self.dynamic_obs_map.data = mapmsg.data
        
        self.dynamic_obs_map_data_array = self.data_array

        self.received_map = True

        self.pubpoints(points=wallpts)

#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = PlannerNode('planner')

    # Spin the node until interrupted.
    try:
        rclpy.spin(node)
    except BaseException as ex:
        print("Ending due to exception: %s" % repr(ex))
        traceback.print_exc()

    # Shutdown the node and ROS.
    node.shutdown()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
