"""Offline reachability map of all shelf/table cells for both arms (no Gazebo, no move_group).

ros2 launch fr3_cooperative_control reachability_map.launch.py output:=/tmp/reachability.csv
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from fr3_moveit_params import moveit_setup  # noqa: E402  (shared helper next to this file)
import compartment_layout as compartment  # noqa: E402  (eight-cell shelves)
import pedestal  # noqa: E402  (hand-off pedestal)
import workcell_layout  # noqa: E402  (cell layout variants)
from ament_index_python.packages import get_package_share_directory  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('shelf2_y', default_value='1.25',
                              choices=['1.15', '1.20', '1.25']),
        DeclareLaunchArgument('output', default_value='reachability.csv',
                              description='CSV file with one row per arm, cell and grasp'),
        DeclareLaunchArgument('seeds', default_value='24',
                              description='IK seeds per arm, cell and grasp'),
        DeclareLaunchArgument('world_layout', default_value='classic',
                              choices=['classic', 'compartment'],
                              description='compartment: empty 4x2 racks, cells at x=+-0.1425'),
        DeclareLaunchArgument('neighbours', default_value='false', choices=['true', 'false'],
                              description='compartment: cubes in every shelf 1 cell but source'),
        DeclareLaunchArgument('source_row', default_value='3', choices=['1', '2', '3', '4']),
        DeclareLaunchArgument('source_col', default_value='1', choices=['1', '2']),
        DeclareLaunchArgument('static_pairs', default_value='true', choices=['true', 'false'],
                              description='SRDF cube-vs-rack exceptions (false: diagnosis)'),
        DeclareLaunchArgument('layout', default_value='current', choices=['current', 'u_cell'],
                              description='u_cell: shelves facing each other, table between, '
                                          'arms side by side on stands (see workcell_layout.py)'),
        *[DeclareLaunchArgument(k, default_value=str(v)) for k, v in
          workcell_layout.U_CELL.items()],
        DeclareLaunchArgument('pedestal_height', default_value='0.0',
                              description='Hand-off pedestal height on the table (0 = none)'),
        DeclareLaunchArgument('pedestal_size', default_value='0.06'),
        DeclareLaunchArgument('pedestal_only', default_value='false', choices=['true', 'false'],
                              description='Evaluate only the pedestal cell'),
        DeclareLaunchArgument('grasp_set', default_value='basic', choices=['basic', 'extended'],
                              description='basic: side/top grasps; extended: pitched and inner'),
        DeclareLaunchArgument('x_offsets', default_value='[-0.15, 0.0, 0.15]',
                              description='Box x offsets from the board centre (m)'),
        DeclareLaunchArgument('insets', default_value='[0.03, 0.10]',
                              description='Box centre depth behind the front edge (m)'),
        DeclareLaunchArgument('include_table', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('report_contacts', default_value='false', choices=['true', 'false'],
                              description='Debug: print the contacts blocking NO_IK cases'),
        DeclareLaunchArgument('check_collisions', default_value='true', choices=['true', 'false'],
                              description='Debug: false ignores collisions (pure reach)'),
        DeclareLaunchArgument('own_shelf_only', default_value='false', choices=['true', 'false'],
                              description='Each arm only evaluates the shelf on its own side'),
        DeclareLaunchArgument('plan_margin', default_value='0.07',
                              description='Joint-limit margin for the holding posture (rad)'),
        DeclareLaunchArgument('exec_margin', default_value='0.05',
                              description='Joint-limit margin along the exit path (rad)'),
        OpaqueFunction(function=setup),
    ])


def setup(context):
    moveit, _, parameters = moveit_setup(LaunchConfiguration('shelf2_y').perform(context))
    layout = {}
    cell = None
    if LaunchConfiguration('layout').perform(context) == 'u_cell':
        cell = {k: float(LaunchConfiguration(k).perform(context)) for k in workcell_layout.U_CELL}
        moveit.robot_description['robot_description'] = workcell_layout.apply_robot_and_table(
            moveit.robot_description['robot_description'], cell)
        moveit.robot_description_semantic['robot_description_semantic'] = workcell_layout.srdf(
            moveit.robot_description_semantic['robot_description_semantic'], cell)
        layout.update({'handoff_x': cell['handoff_x'], 'handoff_y': cell['handoff_y']})
    if LaunchConfiguration('world_layout').perform(context) == 'compartment':
        cfg = compartment.load_config(get_package_share_directory('fr3_cooperative_control'))
        if cell is not None:
            cfg = workcell_layout.shelf_config(cfg, cell)
        moveit.robot_description['robot_description'] = compartment.prototype_description(
            moveit.robot_description['robot_description'], cfg)
        srdf = compartment.prune_shelf_collision_exceptions(
            moveit.robot_description_semantic['robot_description_semantic'])
        if LaunchConfiguration('neighbours').perform(context) == 'true':
            source = compartment.cell(cfg, 1, int(LaunchConfiguration('source_row').perform(context)),
                                      int(LaunchConfiguration('source_col').perform(context)))
            occupied = [c for c in compartment.cell_targets(cfg)
                        if c['shelf'] in cfg['initially_occupied_shelves'] and c != source]
            moveit.robot_description['robot_description'] = compartment.add_planning_neighbours(
                moveit.robot_description['robot_description'], cfg, occupied)
            if LaunchConfiguration('static_pairs').perform(context) == 'true':
                srdf = compartment.allow_static_neighbour_pairs(srdf, occupied)
        moveit.robot_description_semantic['robot_description_semantic'] = srdf
        layout['shelf_lift'] = float(cfg['lift'])

    height = float(LaunchConfiguration('pedestal_height').perform(context))
    size = float(LaunchConfiguration('pedestal_size').perform(context))
    hx, hy = (cell['handoff_x'], cell['handoff_y']) if cell is not None else (0.0, 0.05)
    moveit.robot_description['robot_description'] = pedestal.add_pedestal(
        moveit.robot_description['robot_description'], hx, hy, height, size)
    layout.update({'pedestal_height': height, 'pedestal_size': size,
                   'pedestal_only': LaunchConfiguration('pedestal_only').perform(context) == 'true'})

    def floats(name):
        text = LaunchConfiguration(name).perform(context).strip().strip('[]')
        return [float(v) for v in text.split(',') if v.strip()]

    def flag(name):
        return LaunchConfiguration(name).perform(context) == 'true'

    return [Node(package='fr3_cooperative_control', executable='reachability_map',
                 name='reachability_map', output='screen',
                 parameters=parameters + [{
                     'use_sim_time': False,
                     'output': LaunchConfiguration('output').perform(context),
                     'seeds': int(LaunchConfiguration('seeds').perform(context)),
                     'plan_margin': float(LaunchConfiguration('plan_margin').perform(context)),
                     'exec_margin': float(LaunchConfiguration('exec_margin').perform(context)),
                     'grasp_set': LaunchConfiguration('grasp_set').perform(context),
                     'x_offsets': floats('x_offsets'), 'insets': floats('insets'),
                     'include_table': flag('include_table'),
                     'check_collisions': flag('check_collisions'),
                     'report_contacts': flag('report_contacts'),
                     'own_shelf_only': flag('own_shelf_only'), **layout}])]
