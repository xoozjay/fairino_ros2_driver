# fr_moveit_config

MoveIt 2 configuration for Fairino robots, one arm or the dual-robot cell.

## Features

- **Parameterized configuration**: Single handwritten configuration package supporting the Fairino models of `fr_description` (`fairino3_v5`, `fairino5_v5`, `fairino10_v5`, `fairino3_v6`, `fairino5_v6`, `fairino10_v6`, `fairino16_v6`, `fairino20_v6`, `fairino30_v6`, `fr3wml`, `fr3wms`, `fr5wm`) and optional end-effector grippers (DH-Robotics `pgi140`). Known limit (TODO.md): a non-empty `tf_prefix` does not work yet with `move_group.launch.py`; the dual cell below is not affected.
- **Planners**: Default OMPL planning pipeline with Pilz Industrial Motion Planner (`PTP`, `LIN`, `CIRC`, and the sequence capabilities `MoveGroupSequenceAction` / `MoveGroupSequenceService`).
- **Safety**:
  - Finger-to-finger CAD self-collision is disabled per design.
  - Arm-to-gripper collisions are strictly preserved to catch dangerous configurations.
  - Controller execution duration margin configured to 31.0 s for the gripper controller.

## Quick Start

### 1. Launch Robot Control (Mock or Real)

```bash
# Mock robot
ros2 launch fr_robot_driver fr_control.launch.py model:=fairino5_v6 use_mock_hardware:=true

# Or real robot
ros2 launch fr_robot_driver fr_control.launch.py model:=fairino5_v6 use_mock_hardware:=false ip:=$FR_ROBOT_IP
```

### 2. Launch MoveIt Move Group

```bash
ros2 launch fr_moveit_config move_group.launch.py model:=fairino5_v6
```

Optional arguments (give the same values as to `fr_control.launch.py`):
- `model`: robot model (default `fairino5_v6`)
- `tf_prefix`: link/joint prefix (default `""`; does not work yet, see TODO.md)
- `namespace`: ROS namespace (default `""`)
- `gripper`: end-effector gripper (`none` or `pgi140`)

### 3. Launch RViz (Optional)

```bash
ros2 launch fr_moveit_config moveit_rviz.launch.py model:=fairino5_v6
```

It takes the same arguments as `move_group.launch.py`.

## Dual-Robot Cell

`dual_cell.launch.py` starts the drivers of both arms, one `move_group` that checks each arm against the other one, the grippers and the workbench, and RViz (`launch_rviz:=false` to leave it out):

```bash
ros2 launch fr_moveit_config dual_cell.launch.py                              # mock
ros2 launch fr_moveit_config dual_cell.launch.py cell_file:=/path/my_cell.yaml   # another layout
ros2 launch fr_moveit_config dual_cell.launch.py use_mock_hardware:=false alice_ip:=<ip> bob_ip:=<ip>
```

- Planning groups: `alice_arm`, `bob_arm`, `alice_gripper`, `bob_gripper` (a gripper group exists only if the cell file gives that arm a gripper).
- Models, base poses and grippers come from the cell file (default `fr_robot_driver/config/dual_cell.yaml`).
- `dual_cell.launch.py` hands the same cell file to `fr_robot_driver`'s `dual_fr_cell.launch.py` and to `dual_move_group.launch.py`. If you start those two separately, give both the same `cell_file`: nothing checks it, and with different files MoveIt plans around an arm that stands somewhere else.
- A plan treats the other arm as standing still where it is. Keep it still until the motion has ended; `move_group` executes one trajectory at a time.
- Real hardware: an emergency stop of one arm, or losing it, puts the other one into emergency stop too (`linked_estop:=false` turns this off, and is needed to run one arm alone). It does not replace an external emergency stop wired to both control boxes. See `fr_robot_driver/README.md` for both.

## Reproducing Collision Matrices

Self-collision disabling matrices for each robot model under `config/<model>/collisions.srdf.xacro` are generated using MoveIt Setup Assistant's `collisions_updater`:

```bash
# Example for fairino5_v6:
xacro $(ros2 pkg prefix --share fr_robot_driver)/urdf/fr_controlled.urdf.xacro model:=fairino5_v6 > /tmp/robot.urdf
echo '<robot name="fr_robot"/>' > /tmp/dummy.srdf
/opt/ros/jazzy/lib/moveit_setup_assistant/collisions_updater \
  --urdf /tmp/robot.urdf \
  --srdf /tmp/dummy.srdf \
  --output /tmp/out.srdf \
  --default --always --trials 10000
```
