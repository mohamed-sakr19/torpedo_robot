import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    esp_ip = LaunchConfiguration('esp_ip')
    camera_source = LaunchConfiguration('camera_source')
    fake_esp = LaunchConfiguration('fake_esp')

    fake_esp_path = os.path.expanduser('~/torpedo_ws/fake_esp32.py')

    fake_esp_proc = ExecuteProcess(
        cmd=['python3', fake_esp_path],
        output='screen',
        condition=IfCondition(fake_esp),
    )

    bridge = Node(
        package='torpedo_robot',
        executable='esp_bridge_node',
        name='esp_bridge_node',
        output='screen',
        parameters=[{'esp_ip': ParameterValue(esp_ip, value_type=str)}],
    )

    camera = Node(
        package='torpedo_robot',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{'source': ParameterValue(camera_source, value_type=str)}],
    )

    detector = Node(
        package='torpedo_robot',
        executable='cube_detector_node',
        name='cube_detector_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('detect')),
    )

    gui = Node(
        package='torpedo_robot',
        executable='gui_node',
        output='screen',
    )

    # closing the GUI window shuts down everything else
    close_all = RegisterEventHandler(
        OnProcessExit(target_action=gui, on_exit=[EmitEvent(event=Shutdown())])
    )

    return LaunchDescription([
        DeclareLaunchArgument('esp_ip', default_value='127.0.0.1'),
        DeclareLaunchArgument('camera_source', default_value='test'),
        DeclareLaunchArgument('fake_esp', default_value='true'),
        DeclareLaunchArgument('detect', default_value='true'),
        fake_esp_proc,
        bridge,
        camera,
        detector,
        gui,
        close_all,
    ])
