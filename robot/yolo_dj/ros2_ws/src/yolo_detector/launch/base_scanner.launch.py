#!/usr/bin/env python3
"""Launch base_scanner (BASE swerve rotation, head ZED camera).

RMW/domain read from the robot's own running processes: RMW_IMPLEMENTATION is
unset there so the Jazzy default rmw_fastrtps_cpp applies, ROS_DOMAIN_ID is 30.

Default is dry-run. execute:=true rotates the ENTIRE ROBOT.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def _scanner_node(context):
    """Build the base_scanner Node with flags resolved from launch arguments.

    OpaqueFunction so that optional flags (--execute, --follow) can be added
    to the argument list only when requested; a launch Substitution cannot
    conditionally omit a list element.
    """
    args = [
        '--input-topic', LaunchConfiguration('input_topic').perform(context),
        '--model', LaunchConfiguration('model').perform(context),
        '--device', LaunchConfiguration('device').perform(context),
        '--track-kp', LaunchConfiguration('track_kp').perform(context),
        '--target-dist', LaunchConfiguration('target_dist').perform(context),
        '--follow-kv', LaunchConfiguration('follow_kv').perform(context),
        '--detector', LaunchConfiguration('detector').perform(context),
        '--server', LaunchConfiguration('server').perform(context),
        '--dist-method', LaunchConfiguration('dist_method').perform(context),
    ]
    coord = LaunchConfiguration('coord').perform(context)
    if coord:
        args += ['--coord', coord]
    if LaunchConfiguration('execute').perform(context).lower() == 'true':
        args.append('--execute')
    if LaunchConfiguration('follow').perform(context).lower() == 'true':
        args.append('--follow')
    return [Node(package='yolo_detector', executable='base_scanner',
                 name='base_scanner', output='screen', arguments=args)]


def generate_launch_description():
    return LaunchDescription([
        # DJ 2026-11-27: 이미 지정된 RMW 를 따른다 (1124 = rmw_zenoh_cpp, run_scan.sh 가 넘김). 없을 때만 판교 기본 Fast DDS.
        #   판교 원본은 rmw_fastrtps_cpp 고정이라 1124 에서 노드가 Fast DDS 로 떠 zenoh 토픽을 하나도 못 받았다.
        SetEnvironmentVariable('RMW_IMPLEMENTATION', EnvironmentVariable('RMW_IMPLEMENTATION', default_value='rmw_fastrtps_cpp')),
        SetEnvironmentVariable('ROS_DOMAIN_ID', '30'),
        SetEnvironmentVariable('HOME', '/root'),
        SetEnvironmentVariable('YOLO_CONFIG_DIR', '/workspace/.ultralytics'),

        DeclareLaunchArgument('execute', default_value='false'),
        # The viewer comes up with every run. It only subscribes, so it can
        # never affect the scan; if there is no X display it prints to the
        # terminal instead of failing.
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('display', default_value='localhost:99'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('track_kp', default_value='0.9'),        # 10-20: = TRACK_KP_DEFAULT (was 0.6)
        # Phase 2 (2026-09-30): drive toward the person using the lidar
        # distance and stop when anything is < 0.6 m from the body. Off by
        # default so the phase-1 rotation-only behaviour is unchanged.
        DeclareLaunchArgument('follow', default_value='false'),
        DeclareLaunchArgument('target_dist', default_value='1.5'),
        DeclareLaunchArgument('follow_kv', default_value='1.0'),       # 10-20: = FOLLOW_KV_DEFAULT (was 0.5)
        # Phase 3 (2026-10-01): YOLO on the smc3 server over 5G. local keeps the
        # phase-1/2 behaviour; auto = server with automatic fallback to local.
        DeclareLaunchArgument('detector', default_value='local'),
        DeclareLaunchArgument('server', default_value='http://172.16.4.10:8011'),
        # 2026-10-14: person distance = lidar cluster under the bbox (window = old method)
        DeclareLaunchArgument('dist_method', default_value='cluster'),
        # 2026-10-14 scenario 3: s3_coord URL (empty = off)
        DeclareLaunchArgument('coord', default_value=''),
        DeclareLaunchArgument('device', default_value='0'),
        # 2026-10-16: yolo = viewer runs its own YOLO (old); overlay = draws base_scanner's
        # boxes on the camera JPEG (scenario 3 -- keeps the robot CPU/camera free)
        DeclareLaunchArgument('viewer', default_value='yolo'),
        DeclareLaunchArgument('model',
                              default_value='/workspace/models/yolo11n.pt'),
        DeclareLaunchArgument(
            'input_topic',
            default_value='/zed/zed_node/left/image_rect_color'),

        OpaqueFunction(function=_scanner_node),

        # /opt/venv/bin/python3 explicitly: that is the interpreter with
        # torch/ultralytics (see README section 7).
        ExecuteProcess(
            cmd=['/opt/venv/bin/python3', '/workspace/live_view.py',
                 '--input-topic', LaunchConfiguration('input_topic'),
                 '--model', LaunchConfiguration('model'),
                 '--device', LaunchConfiguration('device'),
                 '--viewer', LaunchConfiguration('viewer')],
            output='screen',
            additional_env={'DISPLAY': LaunchConfiguration('display')},
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('gui'), "' == 'true' and '",
                LaunchConfiguration('record'), "' != 'true'"]))),

        # same viewer, recording to mp4
        ExecuteProcess(
            cmd=['/opt/venv/bin/python3', '/workspace/live_view.py',
                 '--input-topic', LaunchConfiguration('input_topic'),
                 '--model', LaunchConfiguration('model'),
                 '--device', LaunchConfiguration('device'),
                 '--viewer', LaunchConfiguration('viewer'),
                 '--record'],
            output='screen',
            additional_env={'DISPLAY': LaunchConfiguration('display')},
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('gui'), "' == 'true' and '",
                LaunchConfiguration('record'), "' == 'true'"]))),
    ])
