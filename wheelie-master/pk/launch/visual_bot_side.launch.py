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
                        'urdf/bot_pacman_simple_front_caster.urdf')

    # Load the robot's URDF file (XML).
    with open(urdf, 'r') as file:
        robot_description = file.read()

    # Locate the RVIZ configuration file.
    rvizcfg = os.path.join(pkgdir('pk'), 'rviz/viewbot.rviz')

    # Locate the map.
    mapfile = os.path.join(pkgdir('shared169'), 'maps/churchsidemaze1.yaml')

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
    
    node_localize  = Node(
        name       = 'localize',
        package    = 'pk',
        executable = 'localize',
        on_exit    = Shutdown()) 
    
    # The map server publishes an existing map.  It is part of the
    # navigation stack, which requires a lifecycle manager to start.
    node_map_server = Node(
        name       = 'map_server',
        package    = 'nav2_map_server',
        executable = 'map_server',
        output     = 'screen',
        parameters = [{'yaml_filename': mapfile},
                      {'topic_name':    "map"},
                      {'frame_id':      "map"}])
    
    node_map_server_occupancy_grid = Node(
    name       = 'map_server',
    package    = 'nav2_map_server',
    executable = 'map_server',
    output     = 'screen',
    parameters = [{'yaml_filename': mapfile},
                    {'topic_name':    "occupancy_grid"},
                    {'frame_id':      "map"}])


    # The Lifecycle manager allows for a smooth bring-up and shutdown
    # of many components, in this case just the map server.
    node_lifecycle = Node(
        name       = 'lifecycle_manager_localization',
        package    = 'nav2_lifecycle_manager',
        executable = 'lifecycle_manager',
        output     = 'screen',
        parameters = [{'autostart':    True},
                      {'node_names':   ['map_server']}])

    ######################################################################
    # RETURN THE ELEMENTS, built into a Launch Description list

    return LaunchDescription([
        # Start the robot_state_publisher and RVIZ.
        node_robot_state_publisher,
        node_rviz,
        # node_localize,
        node_map_server,
        node_lifecycle
    ])
