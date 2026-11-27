#!/usr/bin/env python3
"""Launch the generic YOLO detector node (PLAN.md step 3).

Publishes /yolo/detections (vision_msgs/Detection2DArray) and
/yolo/image_annotated (sensor_msgs/Image).  Commands nothing.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    input_topic = LaunchConfiguration('input_topic')

    return LaunchDescription([
        SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '30'),
        SetEnvironmentVariable('HOME', '/root'),
        SetEnvironmentVariable('YOLO_CONFIG_DIR', '/workspace/.ultralytics'),

        DeclareLaunchArgument('fake_camera', default_value='false'),
        DeclareLaunchArgument('model_path',
                              default_value='/workspace/models/yolo11n.pt'),
        DeclareLaunchArgument('conf', default_value='0.25'),
        DeclareLaunchArgument('device', default_value='0'),
        DeclareLaunchArgument('imgsz', default_value='640'),
        DeclareLaunchArgument(
            'input_topic',
            default_value='/zed/zed_node/left/image_rect_color'),

        Node(package='yolo_detector', executable='fake_camera',
             name='fake_camera', output='screen',
             condition=IfCondition(LaunchConfiguration('fake_camera')),
             arguments=['--topic', input_topic, '--person-after', '0.0']),

        Node(package='yolo_detector', executable='yolo_node',
             name='yolo_node', output='screen',
             # Explicit value_type: without it a launch argument like
             # device:='0' is YAML-parsed as INTEGER and clashes with the
             # STRING declaration inside the node.
             parameters=[{
                 'model_path': ParameterValue(
                     LaunchConfiguration('model_path'), value_type=str),
                 'conf': ParameterValue(
                     LaunchConfiguration('conf'), value_type=float),
                 'device': ParameterValue(
                     LaunchConfiguration('device'), value_type=str),
                 'imgsz': ParameterValue(
                     LaunchConfiguration('imgsz'), value_type=int),
                 'input_topic': ParameterValue(
                     input_topic, value_type=str),
             }]),
    ])
