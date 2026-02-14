#!/usr/bin/env python3
#
#   Node:       /localize
#   Publish:    /cmd_vel                geometry_msgs/Twist
#   Subscribe:  /odom                   nav_msgs/Odometry
#               /goal_pose              geometry_msgs/PoseStamped
#
#
import rclpy
import traceback
import time
import tf2_ros

from math import pi, atan2, sqrt, cos, sin
import numpy as np

from shared169.planartransform  import PlanarTransform
from std_msgs.msg       import Bool  

from rclpy.time                           import Time, Duration
from rclpy.node                           import Node
from rclpy.executors                      import MultiThreadedExecutor
from rclpy.callback_groups                import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg                    import Point, PoseWithCovarianceStamped, Pose, PoseStamped
from nav_msgs.msg                         import Odometry, OccupancyGrid
from sensor_msgs.msg                      import LaserScan       
from geometry_msgs.msg                    import TransformStamped, Vector3
from visualization_msgs.msg               import MarkerArray, Marker
from std_msgs.msg                         import ColorRGBA
from tf2_ros                              import TransformBroadcaster
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from rclpy.qos                            import QoSProfile, DurabilityPolicy


WALLTHRESHOLD = 50

#
#   Utilities
#

def transform_broadcast(broadcaster, timestamp, frame_id, child_frame_id, plane_transf): 
        trans = TransformStamped()
        trans.header.stamp            = timestamp
        trans.header.frame_id         = frame_id
        trans.child_frame_id          = child_frame_id
        trans.transform               = plane_transf.toTransform()
        broadcaster.sendTransform(trans)

#
#   Autodrive Node
#
class LocalizeNode(Node):
    # Initialization.
    def __init__(self, name):
        # Initialize the node, naming it as specified
        super().__init__(name)

        fastgroup = MutuallyExclusiveCallbackGroup()
        slowgroup = MutuallyExclusiveCallbackGroup()

        # Create the publishers for the pose
        self.pubpose = self.create_publisher(PoseStamped, '/pose', 1)

        # Create the publishers for the markers
        self.pubmarker = self.create_publisher(MarkerArray, 'visualization_marker_array', 1)

        # Create a subscriber to listen to current position and orientation
        self.subodom = self.create_subscription(
            Odometry, 'odom', self.cb_odom, 10, callback_group=fastgroup)
        
        # Create a subscriber to listen to incoming pose estimate position and orientation
        self.subpose = self.create_subscription(
            PoseWithCovarianceStamped, 'initialpose', self.cb_pose_estimate, 10)
        
        self.subgoaldone = self.create_subscription(
            Bool, 'spin', self.cb_spin, 10)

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

        # Initialize the transform broadcaster
        self.tfbroadcaster = TransformBroadcaster(self)

        self.map2odom = PlanarTransform.identity() 
        #self.map2lidar = PlanarTransform.identity()

        # Initialize the STATIC transform broadcaster.
        self.statictfbroadcaster = StaticTransformBroadcaster(self)

        # Create a subscriber for the map data.  Note this topic uses
        # a quality of service with durability TRANSIENT_LOCAL
        # allowing new subscribers to get the last sent message.
        quality = QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             depth=1)
        self.create_subscription(
            OccupancyGrid, '/map', self.cb_mapmsg, quality, callback_group=slowgroup)
        
        self.subscan = self.create_subscription(
            LaserScan, 'scan', self.cb_scanmsg,  1, callback_group=slowgroup)
        self.nearestwallpts = []
        self.spinning = False
        self.updatetransform = 0.3

    # Shutdown
    def shutdown(self):
        # Shut down the node.
        self.destroy_node()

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

    def publines(self, points1, points2, frame = 'map', timestamp = None):
        # Grab a timestamp, if none was passed.
        if timestamp is None:
            timestamp = self.get_clock().now().to_msg()

        # Create the marker message.
        markermsg = Marker()
        markermsg.header.stamp    = timestamp
        markermsg.header.frame_id = frame

        markermsg.ns     = 'lines'          # Choose an appropriate namespace
        markermsg.id     = 0                # Overwrite data with the same ID

        markermsg.action = Marker.ADD
        markermsg.type   = Marker.LINE_LIST
        markermsg.pose   = Pose()
        markermsg.scale  = Vector3(x=0.03, y=0.03, z=0.03)
        markermsg.color  = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)

        markermsg.points = []   # For LINE_LIST, connect p0-p1, p2-p3, etc.

        for (pt1,pt2) in zip(points1, points2, strict=True):
            markermsg.points.append(Point(x=pt1[0], y=pt1[1], z=0.0))
            markermsg.points.append(Point(x=pt2[0], y=pt2[1], z=0.0))

        # Add the marker message to a marker array (could add more).
        markerarraymsg = MarkerArray()
        markerarraymsg.markers.append(markermsg)

        # Send the marker array.
        self.pubmarker.publish(markerarraymsg)

    def cb_pose_estimate(self, msg):
        msgframe = msg.header.frame_id

        # Check ref frame from RVIZ
        # Grab the latest transform (leaving the time as zero = unspecified).
        tfparent = 'base'
        tfchild  = 'odom'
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
        base2odom = PlanarTransform.fromTransform(tfmsg.transform) 

        # Planar transform of point
        pt = PlanarTransform(msg.pose.pose.position.x, msg.pose.pose.position.y, 
                             msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)

        # check to make sure rviz frame is map
        if msgframe == 'map':
            self.map2odom = pt * base2odom
        else:
            self.get_logger().error("Not in correct frame")

        try:
            timestamp = msg.header.stamp
        except:
            self.get_logger().error("Ill-formed /scan message!")
            return

        # Create the transform and broadcast (reuse the time stamp).
        transform_broadcast(self.tfbroadcaster, timestamp, 'map', 'odom', self.map2odom)


    # Current position and orientation subscription callback
    def cb_odom(self, msg):
        try:
            timestamp = msg.header.stamp
        except:
            self.get_logger().error("Ill-formed /odom message!")
            return
        
        curr_pos_x = msg.pose.pose.position.x
        curr_pos_y = msg.pose.pose.position.y
        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w
        curr_theta = 2 * atan2(z,w)

        odom2base = PlanarTransform.basic(curr_pos_x, curr_pos_y, curr_theta)
        try:
            map2base =  self.map2odom * odom2base

            new_pose = PoseStamped()
            new_pose.header.stamp            = timestamp
            new_pose.header.frame_id         = 'map'
            new_pose.pose                    = map2base.toPose() 

            self.pubpose.publish(new_pose)
        except:
            self.get_logger().error("Not received map2odom transform yet")
            return


    # Lidar Scan Message Callback
    def cb_scanmsg(self, scanmsg):
        tic = self.get_clock().now()
        try:
            timestamp = scanmsg.header.stamp
        except:
            self.get_logger().error("Ill-formed /scan message!")
            return

        # transforms
        try:
            odom2lidar_tfmsg = self.tfBuffer.lookup_transform("odom", "lidar", timestamp)
            #map2grid_tfmsg = self.tfBuffer.lookup_transform("map", "grid", timestamp)     
        except tf2_ros.TransformException as ex:
            self.get_logger().warn("Callback unable to get TF")
            self.get_logger().warn("Exception: %s" % str(ex))
            transform_broadcast(self.tfbroadcaster, timestamp, 'map', 'odom', self.map2odom)
            return

        odom2lidar = PlanarTransform.fromTransform(odom2lidar_tfmsg.transform)
        #map2grid = PlanarTransform.fromTransform(map2grid_tfmsg.transform)

        if scanmsg.header.frame_id == 'lidar':
            map2lidar =  self.map2odom * odom2lidar
        else:
            self.get_logger().error("Not in correct frame")

        if (len(scanmsg.ranges) == 1080 and len(self.nearestwallpts) != 0):
            # alpha = idx * angle_inc
            # r = scan_data[idx]
            # (alpha, r)
            r = np.array(scanmsg.ranges)
            alphas = np.array(np.arange(scanmsg.angle_min, scanmsg.angle_max, scanmsg.angle_increment))
            error_idx = np.concatenate((np.where(r < 0.15)[0], np.where(r > 12.0 )[0]))

            # remove erroneous pts
            r = np.delete(r, error_idx)
            alphas = np.delete(alphas, error_idx)
            scan_data = np.vstack((alphas, r))

            # convert to x,y in grid
            scan_pts_x = np.array(scan_data[1]*np.cos(scan_data[0])) 
            scan_pts_y = np.array(scan_data[1]*np.sin(scan_data[0]))

            scan_pts = np.vstack([scan_pts_x, scan_pts_y])

            #self.get_logger().info("Scan Pts: %s" % scan_pts)

            nearestpts_wall = []
            nearestpts_scan = []
            mappts = np.zeros((0,2))
            for i in range(scan_pts.shape[1]):
                # if i in range(0, int(scan_pts.shape[1]/4)) or i in range(int(3*scan_pts.shape[1]/4), int(scan_pts.shape[1])):
                if i % 32:
                    scan_pts_lidar = PlanarTransform.basic(scan_pts[0, i], scan_pts[1, i], alphas[i])
                    map_pt = map2lidar * scan_pts_lidar
                    mappts = np.vstack([mappts, np.array([map_pt.x(), map_pt.y()])])

                    diff = self.nearestwallpts - np.array([map_pt.px, map_pt.py])  # shape (200, 200, 2)
                    dist_sq = np.sum(diff**2, axis=2)  # shape (200, 200)
                    min_vu = np.unravel_index(np.argmin(dist_sq), dist_sq.shape)
                
                    nearestpt = self.nearestwallpts[min_vu]
                    dist = np.sqrt((nearestpt[0] - map_pt.px)**2 + (nearestpt[1] - map_pt.py)**2)

                    # outliers
                    if dist < 0.5:
                        nearestpts_wall.append(nearestpt)
                        nearestpts_scan.append([map_pt.px, map_pt.py])
            

            nearestpts_wall = np.array(nearestpts_wall)
            nearestpts_scan = np.array(nearestpts_scan)
            #self.get_logger().info(f"scanpts = {nearestpts_scan}")
            #self.get_logger().info(f"scanpts = {nearestpts_wall}")
            N = nearestpts_wall.size
            # # Test
            # nearestpts_wall = np.array([[0.0,1.0], [1.0,1.0], [1.0,0.0], [0.0,0.0]])
            # nearestpts_scan = np.array([[0.75,1.0], [1.75,1.0], [1.75,0.0], [0.75,0.0]])
            
            # DEBUG UNCOMMENT
            # self.publines(nearestpts_scan, nearestpts_wall, "map", timestamp)
            
            if nearestpts_wall.size > 0 and nearestpts_wall.size > 0:
                R_sum = np.sum(nearestpts_scan, axis=0)
                Rx = (1/N)*R_sum[0]
                Ry = (1/N)*R_sum[1]
                Rr = (1/N)*np.sum(nearestpts_scan[:,0]**2 + nearestpts_scan[:,1]**2)

                P_sum = np.sum(nearestpts_wall, axis=0)
                Px = (1/N)*P_sum[0]
                Py = (1/N)*P_sum[1]
                Rp = (1/N)*np.sum(nearestpts_scan[:,0]*nearestpts_wall[:,1] - nearestpts_scan[:,1]*nearestpts_wall[:,0])

                #self.get_logger().info(f"R {Rx, Ry, Rr} and P {Px, Py, Rp}")
                delta_theta = (Rp - (Rx*Py - Ry*Px)) / (Rr - (Rx**2 + Ry**2))
                delta_x = Px - Rx + Ry*delta_theta
                delta_y = Py - Ry - Rx*delta_theta

                delta_transform = PlanarTransform.basic(delta_x, delta_y, delta_theta)
                #self.get_logger().info(f"delta {delta_transform}")
                delta_transform = delta_transform.scale(self.updatetransform)
                self.map2odom = delta_transform * self.map2odom
       # part 1
        toc = self.get_clock().now()
        self.get_logger().info(f"Time Taken: {(toc.nanoseconds - tic.nanoseconds) / 1e9} ")
        transform_broadcast(self.tfbroadcaster, timestamp, 'map', 'odom', self.map2odom)
    
    def cb_spin(self, msg):
        if msg.data == True:
            self.updatetransform = 0
        else:
            self.updatetransform = 0.3
        #self.get_logger().info(f"Spinning? {self.updatetransform}")


    def cb_mapmsg(self, mapmsg):
        # Grab the map info.
        width    = int(mapmsg.info.width)
        height   = int(mapmsg.info.height)
        res      = mapmsg.info.resolution
        map2grid = PlanarTransform.fromPose(mapmsg.info.origin)

        # Broadcast the static map2grid transform.
        tfmsg = TransformStamped()
        tfmsg.header.stamp    = mapmsg.header.stamp
        tfmsg.header.frame_id = 'map'
        tfmsg.child_frame_id  = 'grid'
        tfmsg.transform       = map2grid.toTransform()
        self.statictfbroadcaster.sendTransform(tfmsg)

        # Report.
        self.get_logger().info(
            "Received %dx%d map at resolution %4.3fm -> %5.3fm x %5.3fm" %
            (width, height, res, res * width, res * height))
        self.get_logger().info("Broadcast the map2grid TF of %s" % map2grid)

        data_array = np.array(mapmsg.data)
        data_array = data_array.reshape((height, width))

        wallpts = np.zeros((0,2))
        for v in range(0, height):
            for u in range(0, width):
                if data_array[v][u] > WALLTHRESHOLD:
                    pixel_to_map_x = float(mapmsg.info.origin.position.x + res*float(u))
                    pixel_to_map_y = float(mapmsg.info.origin.position.y + res*float(v))
                    adjacent = data_array[max(0, v-1):min(height, v+2), max(0,u-1):min(width, u+2)]
                    if not np.all(adjacent > WALLTHRESHOLD):
                        wallpts = np.vstack([wallpts, np.array([pixel_to_map_x, pixel_to_map_y])])
        # self.pubpoints(points=wallpts)

        self.nearestwallpts = np.zeros((height, width, 2), dtype=float)
        def nearestwallpt(u,v):
            x_cart = float(mapmsg.info.origin.position.x + res*float(u))
            y_cart = float(mapmsg.info.origin.position.y + res*float(v))
            return wallpts[np.argmin(np.sum((np.array([x_cart, y_cart]) - wallpts)**2, axis=1))]
        for v in range(height):
            for u in range(width):
                self.nearestwallpts[v,u] = nearestwallpt(u,v)
        #self.get_logger().info(f"nearestwallpts: {self.nearestwallpts}")


#
#   Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Instantiate the DEMO node.
    node = LocalizeNode('localize')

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
