#!/usr/bin/env python3
"""Launch person_scanner.

RMW_IMPLEMENTATION and ROS_DOMAIN_ID are set here explicitly rather than
inherited from the shell, per PLAN.md.  Both values were read from the robot's
own running processes (/proc/<pid>/environ of ros2_control_node and the camera
nodes): RMW_IMPLEMENTATION is unset there, so the ROS 2 Jazzy default
rmw_fastrtps_cpp applies, and ROS_DOMAIN_ID is 30.

Default is dry-run.  Real motion needs execute:=true, which is intentionally
awkward to type by accident.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    execute = LaunchConfiguration('execute')
    input_topic = LaunchConfiguration('input_topic')
    model = LaunchConfiguration('model')
    fake_camera = LaunchConfiguration('fake_camera')
    person_after = LaunchConfiguration('person_after')

    common = [
        '--input-topic', input_topic,
        '--model', model,
        '--device', LaunchConfiguration('device'),
    ]

    return LaunchDescription([
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '30'),
        SetEnvironmentVariable('HOME', '/root'),
        SetEnvironmentVariable('YOLO_CONFIG_DIR', '/workspace/.ultralytics'),

        DeclareLaunchArgument('execute', default_value='false'),
        DeclareLaunchArgument('fake_camera', default_value='false'),
        DeclareLaunchArgument('person_after', default_value='12.0'),
        DeclareLaunchArgument('device', default_value='0'),
        DeclareLaunchArgument('model',
                              default_value='/workspace/models/yolo11n.pt'),
        DeclareLaunchArgument(
            'input_topic',
            default_value='/zed/zed_node/left/image_rect_color'),

        Node(package='yolo_detector', executable='fake_camera',
             name='fake_camera', output='screen',
             condition=IfCondition(fake_camera),
             arguments=['--topic', input_topic,
                        '--person-after', person_after]),

        Node(package='yolo_detector', executable='person_scanner',
             name='person_scanner', output='screen',
             condition=UnlessCondition(execute),
             arguments=common),

        Node(package='yolo_detector', executable='person_scanner',
             name='person_scanner', output='screen',
             condition=IfCondition(execute),
             arguments=common + ['--execute']),
    ])
