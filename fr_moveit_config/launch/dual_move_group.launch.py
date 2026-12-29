# One move_group (and optionally RViz) for the dual-robot cell of fr_robot_driver's
# dual_fr_cell.launch.py. It plans either arm and checks it against the other one.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_move_group_launch
import yaml

DRIVER_SHARE = get_package_share_directory('fr_robot_driver')
MOVEIT_SHARE = get_package_share_directory('fr_moveit_config')
ARMS = ('alice', 'bob')


def build_moveit_config(cell_file):
    """Repeat the single-arm configuration for each arm, with its tf_prefix and namespace."""
    cell_file = os.path.abspath(cell_file)   # xacro would look next to the xacro file
    with open(cell_file) as f:
        cell = yaml.safe_load(f)

    builder = MoveItConfigsBuilder('fr_robot', package_name='fr_moveit_config')
    builder.robot_description(
        file_path=os.path.join(DRIVER_SHARE, 'urdf', 'dual_cell.urdf.xacro'),
        mappings={'cell_file': cell_file},
    )
    builder.robot_description_semantic(
        file_path=os.path.join(MOVEIT_SHARE, 'srdf', 'dual_cell.srdf.xacro'),
        mappings={'cell_file': cell_file},
    )
    builder.trajectory_execution(moveit_manage_controllers=False)
    builder.planning_pipelines(
        default_planning_pipeline='ompl',
        pipelines=['ompl', 'pilz_industrial_motion_planner'],
    )
    config = builder.to_moveit_configs()

    kinematics = config.robot_description_kinematics['robot_description_kinematics']
    solver = kinematics.pop('arm')
    kinematics.update({f'{arm}_arm': dict(solver) for arm in ARMS})

    planning = config.joint_limits['robot_description_planning']
    planning['joint_limits'] = {
        f'{arm}_{joint}': dict(limits)
        for arm in ARMS for joint, limits in planning['joint_limits'].items()}

    single = config.trajectory_execution['moveit_simple_controller_manager']
    controllers = {
        f'{arm}/{name}': {**single[name], 'joints': [f'{arm}_{j}' for j in single[name]['joints']]}
        for arm in ARMS for name in single['controller_names']
        if name != 'gripper_controller' or cell[arm]['gripper'] != 'none'}
    config.trajectory_execution['moveit_simple_controller_manager'] = {
        'controller_names': list(controllers), **controllers}

    config.move_group_capabilities['capabilities'] = (
        'pilz_industrial_motion_planner/MoveGroupSequenceAction '
        'pilz_industrial_motion_planner/MoveGroupSequenceService'
    )
    return config


def launch_setup(context, *args, **kwargs):
    config = build_moveit_config(LaunchConfiguration('cell_file').perform(context))
    actions = [generate_move_group_launch(config)]
    if LaunchConfiguration('launch_rviz').perform(context).lower() in ('true', '1'):
        # Not generate_moveit_rviz_launch: it expects a /robot_description topic, but in this cell
        # each arm publishes its own description in its namespace.
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(MOVEIT_SHARE, 'config', 'dual_cell.rviz')],
            parameters=[
                config.robot_description,
                config.robot_description_semantic,
                config.robot_description_kinematics,
                config.planning_pipelines,
                config.joint_limits,
            ],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('cell_file',
                              default_value=os.path.join(DRIVER_SHARE, 'config', 'dual_cell.yaml'),
                              description='The file given to dual_fr_cell.launch.py'),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
