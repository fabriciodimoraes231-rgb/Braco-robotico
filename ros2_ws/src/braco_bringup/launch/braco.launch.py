"""
Braço real.

  ros2 launch braco_bringup braco.launch.py                 # agente + RSP + ponte
  ros2 launch braco_bringup braco.launch.py sliders:=true   # + sliders para mover as juntas
  ros2 launch braco_bringup braco.launch.py rviz:=true      # + RViz (rode num PC com tela, mesma rede)
  ros2 launch braco_bringup braco.launch.py agent:=false    # se o agente roda no Docker

Argumentos: agent (true), agent_port (8888), sliders (false), rviz (false), enable (false).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("braco_description")
    with open(os.path.join(share, "urdf", "braco.urdf")) as f:
        urdf = f.read()

    agent = LaunchConfiguration("agent")
    port = LaunchConfiguration("agent_port")
    sliders = LaunchConfiguration("sliders")
    rviz = LaunchConfiguration("rviz")
    enable = LaunchConfiguration("enable")

    return LaunchDescription([
        DeclareLaunchArgument("agent", default_value="true", description="sobe o micro_ros_agent (UDP)"),
        DeclareLaunchArgument("agent_port", default_value="8888"),
        DeclareLaunchArgument("sliders", default_value="false", description="sliders para comandar as juntas"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("enable", default_value="false", description="liga o torque ao iniciar"),

        Node(package="micro_ros_agent", executable="micro_ros_agent", name="micro_ros_agent",
             arguments=["udp4", "--port", port], output="screen", condition=IfCondition(agent)),

        # /joint_states vem do ESP32 (posição comandada com rampa)
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),

        Node(package="braco_control", executable="command_bridge", output="screen",
             parameters=[{"enable_on_start": enable}]),

        # sliders publicam metas em /braco/joint_goal, não em /joint_states
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             remappings=[("joint_states", "braco/joint_goal")], condition=IfCondition(sliders)),

        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "braco.rviz")],
             condition=IfCondition(rviz)),
    ])
