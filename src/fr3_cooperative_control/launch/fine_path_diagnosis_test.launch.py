"""Offline regression test for the fine-path diagnosis (no Gazebo, no move_group).

ros2 launch fr3_cooperative_control fine_path_diagnosis_test.launch.py
Loads the U work cell planning model (compartment racks, stands, table, pedestal) and runs
fine_path_diagnosis_test, which forces incomplete fine paths for both arms.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from fr3_moveit_params import moveit_setup  # noqa: E402
import compartment_layout as compartment  # noqa: E402
import pedestal  # noqa: E402
import workcell_layout  # noqa: E402


def setup(context):
    moveit, _, parameters = moveit_setup('1.25')
    cell = dict(workcell_layout.U_CELL)
    cfg = workcell_layout.shelf_config(
        compartment.load_config(get_package_share_directory('fr3_cooperative_control')), cell)
    description = workcell_layout.apply_robot_and_table(
        moveit.robot_description['robot_description'], cell)
    description = pedestal.add_pedestal(description, cell['handoff_x'], cell['handoff_y'],
                                        0.08, 0.06)
    moveit.robot_description['robot_description'] = compartment.prototype_description(
        description, cfg)
    moveit.robot_description_semantic['robot_description_semantic'] = \
        compartment.prune_shelf_collision_exceptions(workcell_layout.srdf(
            moveit.robot_description_semantic['robot_description_semantic'], cell))
    return [Node(package='fr3_cooperative_control', executable='fine_path_diagnosis_test',
                 output='screen', parameters=parameters + [{'use_sim_time': False}])]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
