"""Offline single-window preview of one MTC plan. No controller or device client."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import xacro
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def preview(context):
    plan = LaunchConfiguration('plan_file').perform(context)
    if not plan or not Path(plan).is_file():
        raise RuntimeError('plan_file must point to a combined request/result JSON')
    config = get_package_share_directory('agx_arm_moveit')
    model = Path(config) / 'config' / 'agx_arm.urdf.xacro'
    document = xacro.process_file(str(model), mappings=dict(arm_type='piper', effector_type='agx_gripper'))
    urdf = document.documentElement.toxml()
    rviz_config = LaunchConfiguration('rviz_config').perform(context)
    if not rviz_config:
        rviz_config = str(Path(get_package_share_directory('mtc_pick_place')) / 'config' / 'm2_preview.rviz')
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}],
             on_exit=Shutdown()),
        Node(package='mtc_pick_place', executable='m2_preview', output='screen',
             parameters=[{'plan_file': ParameterValue(plan, value_type=str),
                          'playback_speed': float(LaunchConfiguration('playback_speed').perform(context))}],
             on_exit=Shutdown()),
        Node(package='rviz2', executable='rviz2', output='screen', arguments=['-d', rviz_config],
             condition=IfCondition(LaunchConfiguration('gui')), on_exit=Shutdown()),
    ]


def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '96' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('M2 preview requires isolated ROS_DOMAIN_ID=96 and ROS_LOCALHOST_ONLY=1')
    return LaunchDescription([
        DeclareLaunchArgument('plan_file', description='Combined request/result JSON written by tools/run_m2.py'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=''),
        DeclareLaunchArgument('playback_speed', default_value='1.0', description='预览倍速；不修改计划时间'),
        OpaqueFunction(function=preview),
    ])
