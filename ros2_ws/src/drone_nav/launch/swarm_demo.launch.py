"""Enxame de drones ao vivo no RViz (mapa brutalista por padrao).

    ros2 launch drone_nav swarm_demo.launch.py
    ros2 launch drone_nav swarm_demo.launch.py n:=4                  # grade 2x2
    ros2 launch drone_nav swarm_demo.launch.py n:=4 cols:=1          # fila indiana
    ros2 launch drone_nav swarm_demo.launch.py n:=4 throw:=true     # com bolas (formacao ainda falha com bolas)
    ros2 launch drone_nav swarm_demo.launch.py map:=padrao      # mapa simples (sem espinhos)
    ros2 launch drone_nav swarm_demo.launch.py hold:=false      # voam logo para o objetivo padrao
    ros2 launch drone_nav swarm_demo.launch.py rviz:=false

NAO rode junto com rviz_demo.launch.py (os dois escutam /goal_pose).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory("drone_nav"), "config", "swarm.rviz")
    return LaunchDescription([
        DeclareLaunchArgument("n", default_value="3"),
        DeclareLaunchArgument("seed", default_value="1"),
        DeclareLaunchArgument("throw", default_value="false"),
        DeclareLaunchArgument("hold", default_value="true"),
        DeclareLaunchArgument("cols", default_value="2"),
        DeclareLaunchArgument("map", default_value="brutalista"),
        DeclareLaunchArgument("rviz", default_value="true"),
        SetEnvironmentVariable("DRONE_MAP", LaunchConfiguration("map")),
        Node(package="drone_nav", executable="scene_markers_node", output="screen"),
        Node(package="drone_nav", executable="swarm_node", output="screen",
             parameters=[{"n": LaunchConfiguration("n"), "seed": LaunchConfiguration("seed"),
                          "throw": LaunchConfiguration("throw"), "hold": LaunchConfiguration("hold"),
                          "cols": LaunchConfiguration("cols")}]),
        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", rviz_config],
             condition=IfCondition(LaunchConfiguration("rviz")), output="screen"),
    ])
