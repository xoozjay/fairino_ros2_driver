# Copyright (c) 2026-present. fairino_ros2_driver contributors.
# Dual-robot cell: two Fairino robots, alice and bob, around a workbench (UR tutorials'
# my_dual_robot_cell pattern). Models, base poses and grippers come from cell_file
# (config/dual_cell.yaml), which fr_moveit_config reads too.
#
# ros2_control keeps one controller_manager per robot (namespace + tf_prefix), so controllers and TF
# frames never collide. Both arms publish to the same /joint_states, because MoveIt listens to a
# single topic. A third, static robot_state_publisher shows the workbench itself in RViz.

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PACKAGE = 'fr_robot_driver'


def launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory(PACKAGE)
    with open(LaunchConfiguration('cell_file').perform(context)) as f:
        cell = yaml.safe_load(f)
    use_mock_hardware = LaunchConfiguration('use_mock_hardware').perform(context)
    launch_rviz = LaunchConfiguration('launch_rviz').perform(context).lower() in ('true', '1')
    alice_ip = LaunchConfiguration('alice_ip').perform(context)
    bob_ip = LaunchConfiguration('bob_ip').perform(context)
    if use_mock_hardware.lower() not in ('true', '1') and not (alice_ip and bob_ip):
        # two controllers cannot share an address, and a guessed one could reach the wrong robot
        raise RuntimeError('real hardware needs both addresses: alice_ip:=<ip> bob_ip:=<ip>')

    robot_args = {
        'use_mock_hardware': use_mock_hardware,
        # scene-specific initial pose (NOT the standalone ready pose)
        'initial_positions_file': os.path.join(
            pkg_share, 'config', 'workbench_initial_positions.yaml'),
        'use_world_tf': 'true',
        'joint_states_topic': '/joint_states',
    }

    linked_estop = LaunchConfiguration('linked_estop').perform(context).lower() in ('true', '1')

    def robot(name, ip, peer):
        arm = cell[name]
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_share, 'launch', 'fr_control.launch.py')),
            launch_arguments={
                **robot_args,
                'namespace': name,
                'tf_prefix': name + '_',
                'model': arm['model'],
                'gripper': arm['gripper'],
                'ip': ip or '192.168.58.2',   # only read by the real-hardware branch
                'emergency_peers':
                    f'/{peer}/{peer}_fr_robot_hw/emergency_stop' if linked_estop else '',
                'world_origin_xyz': arm['xyz'],
                'world_origin_rpy': arm['rpy'],
            }.items(),
        )

    actions = [
        robot('alice', alice_ip, peer='bob'),
        robot('bob', bob_ip, peer='alice'),

        # Static workbench description (world + table), its own rsp
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            namespace='table',
            parameters=[{
                'robot_description': ParameterValue(
                    Command(['xacro ', os.path.join(
                        pkg_share, 'urdf', 'table_cell.urdf.xacro')]),
                    value_type=str),
            }],
        ),
    ]

    if launch_rviz:
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg_share, 'rviz', 'dual_cell.rviz')],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cell_file',
                              default_value=os.path.join(
                                  get_package_share_directory(PACKAGE), 'config', 'dual_cell.yaml'),
                              description='model, base pose and gripper of alice and bob'),
        DeclareLaunchArgument('use_mock_hardware', default_value='true'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('linked_estop', default_value='true',
                              description='real hardware: an emergency stop of one arm, or losing it, '
                                          'puts the other one into emergency stop too'),
        DeclareLaunchArgument('alice_ip', default_value='',
                              description='real hardware: controller address of alice'),
        DeclareLaunchArgument('bob_ip', default_value='',
                              description='real hardware: controller address of bob'),
        OpaqueFunction(function=launch_setup),
    ])
