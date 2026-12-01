"""GRASS robot on a portal system, kinematic visualisation in RViz2.

    ros2 launch grass_portal_viz portal_demo.launch.py                 # scripted demo (loops)
    ros2 launch grass_portal_viz portal_demo.launch.py mode:=sliders   # joint sliders, for still images
    ros2 launch grass_portal_viz portal_demo.launch.py hold_station:=3 hold_plant:=10   # freeze the demo
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    pkg = get_package_share_directory('grass_portal_viz')
    with open(os.path.join(pkg, 'urdf', 'portal_robot.urdf')) as f:
        urdf = f.read()
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('demo', 'sliders'):
        raise RuntimeError(f"mode must be 'demo' or 'sliders', not '{mode}'")
    rviz = LaunchConfiguration('rviz_config').perform(context) or os.path.join(pkg, 'config', 'portal.rviz')
    demo = mode == 'demo'

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}]),
        # demo: joint timeline + scene; sliders: scene markers only
        Node(package='grass_portal_viz', executable='portal_demo', output='screen',
             parameters=[{'robot_description': urdf, 'animate': demo,
                          'hold_station': int(LaunchConfiguration('hold_station').perform(context)),
                          'hold_plant': int(LaunchConfiguration('hold_plant').perform(context))}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], on_exit=Shutdown()),
    ]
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
        DeclareLaunchArgument('hold_station', default_value='0',
                              description='freeze the demo at this station (1..3), 0 = loop'),
        DeclareLaunchArgument('hold_plant', default_value='0', description='plant (1..20) for hold_station'),
        DeclareLaunchArgument('rviz_config', default_value='', description='RViz config (default: portal.rviz)'),
        OpaqueFunction(function=_setup),
    ])
