# The whole dual-robot cell: drivers of both arms, one move_group and RViz. Use this instead of the
# two launch files it includes, so that both get the same cell_file: with different ones, MoveIt
# would plan around an arm that stands somewhere else.
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

DRIVER_SHARE = get_package_share_directory('fr_robot_driver')
MOVEIT_SHARE = get_package_share_directory('fr_moveit_config')


def include(share, name, **arguments):
    # The group keeps the included file's launch configurations (launch_rviz) from leaking out
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)),
        launch_arguments=arguments.items(),
    )])


def generate_launch_description():
    cell_file = LaunchConfiguration('cell_file')
    return LaunchDescription([
        DeclareLaunchArgument('cell_file',
                              default_value=os.path.join(DRIVER_SHARE, 'config', 'dual_cell.yaml'),
                              description='model, base pose and gripper of alice and bob'),
        DeclareLaunchArgument('use_mock_hardware', default_value='true'),
        DeclareLaunchArgument('alice_ip', default_value='',
                              description='real hardware: controller address of alice'),
        DeclareLaunchArgument('bob_ip', default_value='',
                              description='real hardware: controller address of bob'),
        DeclareLaunchArgument('linked_estop', default_value='true',
                              description='real hardware: an emergency stop of one arm, or losing it, '
                                          'puts the other one into emergency stop too'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        include(DRIVER_SHARE, 'dual_fr_cell.launch.py',
                cell_file=cell_file,
                use_mock_hardware=LaunchConfiguration('use_mock_hardware'),
                alice_ip=LaunchConfiguration('alice_ip'),
                bob_ip=LaunchConfiguration('bob_ip'),
                linked_estop=LaunchConfiguration('linked_estop'),
                launch_rviz='false'),   # MoveIt's RViz shows the cell too
        include(MOVEIT_SHARE, 'dual_move_group.launch.py',
                cell_file=cell_file,
                launch_rviz=LaunchConfiguration('launch_rviz')),
    ])
