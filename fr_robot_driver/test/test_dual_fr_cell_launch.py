"""The linked emergency stop fails silently if the dual-cell launch names the wrong topics."""
import importlib.util
import os
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import Command
import pytest


def load(name):
    path = os.path.join(get_package_share_directory('fr_robot_driver'), 'launch', name)
    spec = importlib.util.spec_from_file_location(name.split('.')[0], path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def run(module, arguments):
    """Run the launch file's setup function; return its actions and its context."""
    context = LaunchContext()
    context.launch_configurations.update(arguments)
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(context)
    return module.launch_setup(context), context


def hardware_parameters(arguments):
    """Return the <hardware> parameters each arm's driver gets; nothing is started."""
    cell, _ = run(load('dual_fr_cell.launch.py'), {
        'use_mock_hardware': 'false', 'alice_ip': '127.0.0.1', 'bob_ip': '127.0.0.2', **arguments})
    arms = {}
    for include in (a for a in cell if isinstance(a, IncludeLaunchDescription)):
        control = load('fr_control.launch.py')
        xacro = []
        control.Command = lambda command: xacro.append(Command(command)) or xacro[-1]
        _, context = run(control, dict(include.launch_arguments))
        hardware = ElementTree.fromstring(xacro[0].perform(context)).find('ros2_control/hardware')
        parameters = {p.get('name'): p.text or '' for p in hardware.findall('param')}
        arms[parameters['namespace']] = parameters
    return arms


def emergency_stop_topic(parameters):
    # ~/emergency_stop of the plugin's node <ns>/<tf_prefix>fr_robot_hw
    return f"/{parameters['namespace']}/{parameters['tf_prefix']}fr_robot_hw/emergency_stop"


def test_each_arm_listens_to_the_other_one():
    arms = hardware_parameters({})
    assert set(arms) == {'alice', 'bob'}
    assert arms['alice']['emergency_peers'] == emergency_stop_topic(arms['bob'])
    assert arms['bob']['emergency_peers'] == emergency_stop_topic(arms['alice'])


@pytest.mark.parametrize('arm', ['alice', 'bob'])
def test_linked_estop_can_be_turned_off(arm):
    assert hardware_parameters({'linked_estop': 'false'})[arm]['emergency_peers'] == ''
