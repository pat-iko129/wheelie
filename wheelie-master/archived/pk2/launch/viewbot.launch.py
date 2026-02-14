"""Launch RVIZ to show the bot URDF

   ros2 launch bot_description viewbot.launch.py

   Note, you may want to change the URDF for a different bot.

"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory as pkgdir

from launch                             import LaunchDescription
from launch.actions                     import Shutdown
from launch_ros.actions                 import Node


#
# Generate the Launch Description
#
def generate_launch_description():

    ######################################################################
    # SELECT THE OPTIONS

    # Locate the URDF.
    urdf = os.path.join(pkgdir('bot_description'),
                        'urdf/bot_pacman_front_caster.urdf')

    # Load the robot's URDF file (XML).
    with open(urdf, 'r') as file:
        robot_description = file.read()

    # Locate the RVIZ configuration file.
    rvizcfg = os.path.join(pkgdir('bot_description'), 'rviz/viewbot.rviz')

    ######################################################################
    # PREPARE THE LAUNCH ELEMENTS

    # Configure a node for the robot_state_publisher.
    node_robot_state_publisher = Node(
        name       = 'robot_state_publisher',
        package    = 'robot_state_publisher',
        executable = 'robot_state_publisher',
        output     = 'screen',
        parameters = [{'robot_description': robot_description}])

    # Configure a node for RVIZ
    node_rviz = Node(
        name       = 'rviz',
        package    = 'rviz2',
        executable = 'rviz2',
        output     = 'screen',
        arguments  = ['-d', rvizcfg],
        on_exit    = Shutdown())
    
    node_wheelcontrolplus = Node(
        name       = 'wheelcontrolplus',
        package    = 'pk2',
        executable = 'wheelcontrolplus',
        on_exit    = Shutdown())
    
    node_odometry = Node(
        name       = 'odometry',
        package    = 'pk2',
        executable = 'odometry',
        on_exit    = Shutdown())
    
    # Configure the standard lidar node.
    # Remap /scanoriginal as the scan data.
    node_lidar = Node(
        name       = 'lidar',
        package    = 'rplidar_ros',
        executable = 'rplidar_composition',
        output     = 'screen',
        parameters = [{'serial_port':      '/dev/ttyUSB0',
                       'serial_baudrate':  115200,          # RPLIDAR A1, A2
                     # 'serial_baudrate':  256000,          # RPLIDAR A3
                       'frame_id':         'lidar',
                       'inverted':         False,
                       'angle_compensate': True,
                       }],
        remappings = [('/scan', '/scanoriginal')],
        on_exit    = Shutdown())

    # Configure a node for the lidar fix!
    # Remap /scanoriginal as the input, /scan as the output.
    # This also stops the lidar when not in use.
    node_lidarfix = Node(
        name       = 'lidarfix',
        package    = 'shared169',
        executable = 'rplidarfix',
        output     = 'screen',
        parameters = [{'timeshift':  0.027,     # This was hand-tuned
                       'startdelay': 3.0,       # Time for the IMU
                       'autostart':  True,      # Turn ON when listening
                       'autostop':   True,      # Turn OFF when unused
                       }],
        remappings = [('/scanin',  '/scanoriginal'),
                      ('/scanout', '/scan')],
        on_exit    = Shutdown())

    ######################################################################
    # RETURN THE ELEMENTS, built into a Launch Description list

    return LaunchDescription([
        # Start the robot_state_publisher and RVIZ.
        node_robot_state_publisher,
        node_rviz,
        node_wheelcontrolplus,
        node_odometry,
        node_lidar,
        node_lidarfix
    ])
