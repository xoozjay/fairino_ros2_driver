"""The dual-cell launch must name joints, links and groups that exist in the cell's URDF."""
import importlib.util
import os
from xml.etree import ElementTree

from ament_index_python.packages import get_package_share_directory
import pytest
import yaml

JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
CELL = {
    'alice': {'model': 'fairino5_v6', 'xyz': '-0.5 0.1 0.8', 'rpy': '0 0 1.5', 'gripper': 'pgi140'},
    'bob': {'model': 'fairino3_v6', 'xyz': '0.6 0 0.8', 'rpy': '0 0 0', 'gripper': 'none'},
}


@pytest.fixture(scope='module')
def launch_file():
    path = os.path.join(
        get_package_share_directory('fr_moveit_config'), 'launch', 'dual_move_group.launch.py')
    spec = importlib.util.spec_from_file_location('dual_move_group', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope='module')
def config(launch_file, tmp_path_factory):
    cell_file = tmp_path_factory.mktemp('cell') / 'cell.yaml'
    cell_file.write_text(yaml.safe_dump(CELL))
    return launch_file.build_moveit_config(str(cell_file))


@pytest.fixture(scope='module')
def urdf(config):
    return ElementTree.fromstring(config.robot_description['robot_description'])


@pytest.fixture(scope='module')
def srdf(config):
    return ElementTree.fromstring(config.robot_description_semantic['robot_description_semantic'])


def test_each_arm_uses_its_model_and_base_pose(urdf):
    joints = {j.get('name'): j for j in urdf.findall('joint')}
    # upper arm lengths: docs/robot_dh_params.md, a of Joint2
    for arm, upper_arm in (('alice', 0.425), ('bob', 0.28)):
        base = next(j for j in joints.values() if j.find('child').get('link') == f'{arm}_base_link')
        assert base.find('parent').get('link') == 'world'
        assert base.find('origin').get('xyz') == CELL[arm]['xyz']
        assert base.find('origin').get('rpy') == CELL[arm]['rpy']
        elbow = joints[f'{arm}_elbow_joint'].find('origin').get('xyz').split()
        assert abs(float(elbow[0])) == upper_arm


def test_srdf_refers_to_the_urdf(urdf, srdf):
    links = {link.get('name') for link in urdf.findall('link')}
    joints = {joint.get('name') for joint in urdf.findall('joint')}
    assert {g.get('name') for g in srdf.findall('group')} == {
        'alice_arm', 'alice_gripper', 'bob_arm'}
    assert {j.get('name') for j in srdf.iter('joint')} <= joints
    pairs = [(d.get('link1'), d.get('link2')) for d in srdf.findall('disable_collisions')]
    assert {link for pair in pairs for link in pair} <= links
    # collisions between the two arms are never disabled
    assert not [p for p in pairs if {link.split('_')[0] for link in p} == {'alice', 'bob'}]


def test_workbench_does_not_collide_with_itself(urdf, srdf):
    legs = {link.get('name') for link in urdf.findall('link')
            if link.get('name').startswith('table_leg_')}
    disabled = {frozenset((d.get('link1'), d.get('link2')))
                for d in srdf.findall('disable_collisions')}
    assert len(legs) == 4
    assert {frozenset(('table_top', leg)) for leg in legs} <= disabled


def test_relative_cell_file(launch_file, tmp_path, monkeypatch):
    (tmp_path / 'cell.yaml').write_text(yaml.safe_dump(CELL))
    monkeypatch.chdir(tmp_path)
    launch_file.build_moveit_config('cell.yaml')


def test_unknown_gripper_is_rejected(launch_file, tmp_path):
    cell_file = tmp_path / 'cell.yaml'
    cell_file.write_text(yaml.safe_dump({**CELL, 'bob': {**CELL['bob'], 'gripper': 'pgi_140'}}))
    with pytest.raises(Exception, match='gripper of bob must be none or pgi140'):
        launch_file.build_moveit_config(str(cell_file))


def test_controllers(config):
    manager = config.trajectory_execution['moveit_simple_controller_manager']
    joints = {name: manager[name]['joints'] for name in manager['controller_names']}
    assert joints == {
        'alice/joint_trajectory_controller': [f'alice_{j}' for j in JOINTS],
        'alice/gripper_controller': ['alice_left_finger_joint'],
        'bob/joint_trajectory_controller': [f'bob_{j}' for j in JOINTS],
    }


def test_kinematics_and_limits(config, urdf):
    kinematics = config.robot_description_kinematics['robot_description_kinematics']
    assert set(kinematics) == {'alice_arm', 'bob_arm'}
    limits = config.joint_limits['robot_description_planning']['joint_limits']
    # without an acceleration limit, MoveIt cannot time a trajectory of that joint
    driven = {j.get('name') for j in urdf.findall('joint')
              if j.get('type') != 'fixed' and j.find('mimic') is None}
    assert driven <= {name for name, limit in limits.items() if limit['has_acceleration_limits']}
    # the URDF of each model has the velocity
    assert not [name for name, limit in limits.items() if 'max_velocity' in limit]
