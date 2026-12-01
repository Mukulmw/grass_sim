"""GRASS robot on a portal system, kinematic visualisation in RViz2.

    ros2 launch grass_portal_viz portal_demo.launch.py                  # control window, demo starts paused
    ros2 launch grass_portal_viz portal_demo.launch.py gui:=false       # no window, demo plays right away
    ros2 launch grass_portal_viz portal_demo.launch.py mode:=sliders    # joint sliders, for still images
    ros2 launch grass_portal_viz portal_demo.launch.py hold_station:=3 hold_plant:=10   # paused at a plant
In the demo, click a plant with the RViz "Publish Point" tool to send the robot there.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _flag(context, name):
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in ('', 'auto'):
        return None
    if value not in ('true', 'false'):
        raise RuntimeError(f"{name} must be 'true' or 'false', not '{value}'")
    return value == 'true'


def _setup(context):
    pkg = get_package_share_directory('grass_portal_viz')
    with open(os.path.join(pkg, 'urdf', 'portal_robot.urdf')) as f:
        urdf = f.read()
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('demo', 'sliders'):
        raise RuntimeError(f"mode must be 'demo' or 'sliders', not '{mode}'")
    rviz = LaunchConfiguration('rviz_config').perform(context) or os.path.join(pkg, 'config', 'portal.rviz')
    demo = mode == 'demo'
    gui = _flag(context, 'gui') is not False
    autostart = _flag(context, 'autostart')
    if autostart is None:
        autostart = not gui            # with the control window, wait for Play

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        # demo: robot motion + scene; sliders: scene markers only
        Node(package='grass_portal_viz', executable='portal_demo', output='screen',
             parameters=[{'robot_description': urdf, 'animate': demo, 'autostart': autostart,
                          'hold_station': int(LaunchConfiguration('hold_station').perform(context)),
                          'hold_plant': int(LaunchConfiguration('hold_plant').perform(context))}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], on_exit=Shutdown()),
    ]
    if demo and gui:
        nodes.append(Node(package='grass_portal_viz', executable='portal_control'))
    if not demo:
        # start the sliders at Green Researcher 2, tray 2, level 2 with the arm stretched into the tray
        nodes.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
                          parameters=[{'robot_description': urdf,
                                       'zeros.portal_x': 2.60, 'zeros.portal_z': 0.8575,
                                       'zeros.j1': 0.0, 'zeros.z_joint': 0.0525, 'zeros.j2': 0.0}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='demo', description='demo | sliders'),
        DeclareLaunchArgument('gui', default_value='true', description='control window (demo mode)'),
        DeclareLaunchArgument('autostart', default_value='auto',
                              description='true | false; auto = paused with the control window, else playing'),
        DeclareLaunchArgument('hold_station', default_value='0',
                              description='skip ahead to this station (1..3) and pause, 0 = off'),
        DeclareLaunchArgument('hold_plant', default_value='0', description='plant (1..20) for hold_station'),
        DeclareLaunchArgument('rviz_config', default_value='', description='RViz config (default: portal.rviz)'),
        OpaqueFunction(function=_setup),
    ])
