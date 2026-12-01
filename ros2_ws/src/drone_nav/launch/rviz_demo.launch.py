"""Sobe o planejador, o drone simplificado, o cenario e o RViz.

    ros2 launch drone_nav rviz_demo.launch.py
    ros2 launch drone_nav rviz_demo.launch.py rviz:=false     # sem RViz (so os nos)
    ros2 launch drone_nav rviz_demo.launch.py throw:=false    # sem bolas (liga depois pelo topico)
    ros2 launch drone_nav rviz_demo.launch.py ballistic:=true # bolas em arco (gravidade) em vez de reta
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory("drone_nav"), "config", "drone.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("ballistic", default_value="false"),
        DeclareLaunchArgument("throw", default_value="true"),
        Node(package="drone_nav", executable="scene_markers_node", output="screen"),
        Node(package="drone_nav", executable="drone_sim_node", output="screen"),
        Node(package="drone_nav", executable="planner_node", output="screen",
             parameters=[{"threat_gravity": PythonExpression(
                 ["9.81 if '", LaunchConfiguration("ballistic"), "' == 'true' else 0.0"])}]),
        Node(package="drone_nav", executable="drone_camera_node", output="screen"),
        Node(package="drone_nav", executable="obstacle_launcher_node", output="screen",
             parameters=[{"enabled": LaunchConfiguration("throw")}],
             condition=UnlessCondition(LaunchConfiguration("ballistic"))),
        Node(package="drone_nav", executable="thrower_node", output="screen",
             parameters=[{"enabled": LaunchConfiguration("throw")}],
             condition=IfCondition(LaunchConfiguration("ballistic"))),
        Node(
            package="rviz2", executable="rviz2", name="rviz2",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("rviz")),
            output="screen",
        ),
    ])
