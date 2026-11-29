"""Table handoff: validated left placement followed by physical right pickup."""
import os
import sys
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from fr3_moveit_params import moveit_setup  # noqa: E402  (shared helper next to this file)
import compartment_layout as compartment  # noqa: E402  (eight-cell shelves)
import pedestal  # noqa: E402  (hand-off pedestal)
import workcell_layout  # noqa: E402  (cell layout variants)

# Task geometry shared with the C++ nodes (see include/fr3_cooperative_control/world_model.hpp).
# Shelf, board and table positions come from the robot description, never from constants here.
BOX_SIZE = 0.04
GAZEBO_Z_OFFSET = 0.05  # Gazebo world z minus MoveIt world z
SPAWN_DROP = 0.001      # spawn the box 1 mm above its support
CELL_INSET = 0.03       # box centre behind the board's front edge
HANDOFF_XY = (0.0, 0.05)
LEVELS = ['1', '2', '3', '4']
SLOTS = ['left', 'center', 'right']
SLOT_OFFSET = 0.10      # left/right slot: box x offset from the board centre (reachability map)
ROWS = ['1', '2', '3', '4']  # compartment rows, 1 = top
COLS = ['1', '2']            # compartment columns, 1 = world -X
COMPARTMENT_CONTACTS = '/compartment/shelf2_contacts'


def slot_dx(slot, inward):
    """x offset of a slot as seen from the table, facing the shelf (right = inward * +x)."""
    return {'left': -1.0, 'center': 0.0, 'right': 1.0}[slot] * inward * SLOT_OFFSET


def _xyz(element):
    text = element.get('xyz', '0 0 0') if element is not None else '0 0 0'
    return [float(v) for v in text.split()]


def _link_boxes(robot, link_name):
    """World-aligned (centre, size) of every box collision of a fixed environment link."""
    link = robot.find(f"./link[@name='{link_name}']")
    joint = robot.find(f"./joint/child[@link='{link_name}']/..")
    if link is None or joint is None:
        raise RuntimeError(f'{link_name} not found in robot description')
    base = _xyz(joint.find('origin'))
    boxes = []
    for collision in link.findall('collision'):
        box = collision.find('geometry/box')
        if box is not None:
            offset = _xyz(collision.find('origin'))
            size = [float(v) for v in box.get('size').split()]
            boxes.append(([b + o for b, o in zip(base, offset)], size))
    if not boxes:
        raise RuntimeError(f'No box collision on {link_name}')
    return boxes


def shelf_inward(robot, shelf):
    """+1 if the shelf lies at +y from the robots, else -1."""
    joint = robot.find(f"./joint[@name='{shelf}_joint']/origin")
    return 1.0 if _xyz(joint)[1] >= 0 else -1.0


def shelf_cell(robot, shelf, level, dx=0.0):
    """Resting box centre in a shelf cell (MoveIt world frame); boards ordered bottom-up."""
    boards = sorted((b for b in _link_boxes(robot, f'{shelf}_link')
                     if b[1][2] < 0.05 and b[1][0] > 0.2 and b[1][1] > 0.2),
                    key=lambda b: b[0][2])
    if not 1 <= int(level) <= len(boards):
        raise RuntimeError(f'{shelf} has no board level {level}')
    center, size = boards[int(level) - 1]
    inward = 1.0 if center[1] >= 0 else -1.0
    front = center[1] - inward * size[1] / 2
    return (center[0] + dx, front + inward * CELL_INSET, center[2] + size[2] / 2 + BOX_SIZE / 2)


def handoff_cell(robot, task):
    """Resting box centre at the hand-off point, on the pedestal if any (MoveIt world frame)."""
    center, size = max(_link_boxes(robot, 'table_link'), key=lambda b: b[1][0] * b[1][1])
    return (task['handoff_x'], task['handoff_y'],
            center[2] + size[2] / 2 + task.get('pedestal_height', 0.0) + BOX_SIZE / 2)


DEFAULT_FINGER_EFFORT = 100.0  # N per finger, franka_hand.xacro joint limit


def gazebo_robot_xml(bringup, shelf_y, rigid_grasp, finger_effort):
    """Gazebo robot description (bringup xacro), finger joint effort limits set to finger_effort.

    gz-sim drives the position-commanded fingers with a velocity servo limited by this effort,
    so it is the squeeze force on the box.
    """
    import xacro  # noqa: PLC0415  (only needed for a generated description)
    xml = xacro.process_file(
        os.path.join(bringup, 'urdf', 'fr3_duo.gazebo.urdf.xacro'), mappings={
            'robot_types': "['fr3v2', 'fr3v2']", 'hand': 'true', 'ee_id': 'franka_hand',
            'gazebo_effort': 'true', 'shelf2_y': shelf_y,
            'box_weld': 'true' if rigid_grasp else 'false'}).toxml()
    root = ET.fromstring(xml)
    for joint in root.findall('joint'):
        limit = joint.find('limit')
        if 'finger_joint' in joint.get('name', '') and limit is not None:
            limit.set('effort', str(finger_effort))
    return ET.tostring(root, encoding='unicode')


def compartment_scene(context, bringup, moveit, task, left_placed, shelf_y, finger_effort,
                      cell=None):
    """Eight-cell shelves: patch the task cells, MoveIt model, Gazebo robot and world.

    Shelf 1 starts full (the source cell holds target_box, the other seven hold neighbour
    cubes); shelf 2 starts empty. Returns (world file, Gazebo robot file, planning robot xml).
    """
    share = get_package_share_directory('fr3_cooperative_control')
    cfg = compartment.load_config(share)
    if abs(cfg['cube_side'] - BOX_SIZE) > 1e-9 or abs(cfg['object_front_inset'] - CELL_INSET) > 1e-9:
        raise ValueError('compartment_shelves.json must match BOX_SIZE and CELL_INSET')
    if cell is not None:
        cfg = workcell_layout.shelf_config(cfg, cell)  # shelves moved; shelf2_y unused
    elif abs(cfg['shelves'][1]['y'] - float(shelf_y)) > 1e-9:
        raise ValueError(f"compartment layout needs shelf2_y:={cfg['shelves'][1]['y']}")
    row = lambda name: int(LaunchConfiguration(name).perform(context))
    source = compartment.cell(cfg, 1, row('source_row'), row('source_col'))
    target = compartment.cell(cfg, 2, row('target_row'), row('target_col'))
    target_level = compartment.level_of(cfg, target['row'])
    task.update({
        'source_level': compartment.level_of(cfg, source['row']), 'source_dx': source['xyz'][0],
        'target_level': target_level, 'target_dx': target['xyz'][0],
        'shelf_lift': float(cfg['lift']),
        'target_support_collision': compartment.board_collision(2, target_level)})
    occupied = [c for c in compartment.cell_targets(cfg)
                if c['shelf'] in cfg['initially_occupied_shelves'] and c != source]
    if not left_placed:  # table-only test: the box starts on the table, shelf 1 stays full
        occupied.append(source)
    # U cell: arms on stands side by side, table resized, hand-off pedestal (MoveIt + Gazebo).
    def layout_robot(description):
        if cell is not None:
            description = workcell_layout.apply_robot_and_table(description, cell)
        return pedestal.add_pedestal(description, task['handoff_x'], task['handoff_y'],
                                     task['pedestal_height'], task['pedestal_size'])
    if cell is not None:
        moveit.robot_description_semantic['robot_description_semantic'] = workcell_layout.srdf(
            moveit.robot_description_semantic['robot_description_semantic'], cell)
    # MoveIt model: compartment racks, neighbour cubes as fixed links, checked rack contacts.
    description = compartment.prototype_description(
        layout_robot(moveit.robot_description['robot_description']), cfg)
    description = compartment.add_planning_neighbours(description, cfg, occupied)
    moveit.robot_description['robot_description'] = description
    moveit.robot_description_semantic['robot_description_semantic'] = \
        compartment.allow_static_neighbour_pairs(compartment.prune_shelf_collision_exceptions(
            moveit.robot_description_semantic['robot_description_semantic']), occupied)
    # Gazebo: same racks, target-shelf contact sensor, physical neighbour cubes.
    directory = tempfile.mkdtemp(prefix='fr3_compartment_')
    gazebo_robot = layout_robot(
        gazebo_robot_xml(bringup, shelf_y, task['rigid_grasp'], finger_effort))
    robot_file = compartment.physical_description(gazebo_robot, cfg, directory,
                                                  COMPARTMENT_CONTACTS)
    world = ET.parse(os.path.join(bringup, 'worlds', 'placement.sdf')).getroot()
    for c in occupied:
        compartment.add_world_cube(world.find('world'), cfg, c, GAZEBO_Z_OFFSET + SPAWN_DROP)
    world_file = os.path.join(directory, 'world.sdf')
    ET.ElementTree(world).write(world_file)
    print(f"[compartment] source shelf 1 r{source['row']}c{source['col']} -> "
          f"shelf 2 r{target['row']}c{target['col']}; scene in {directory}", flush=True)
    return world_file, str(robot_file), ET.fromstring(description)


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('right_stage', default_value='pick',
                              choices=['pick', 'shelf_hold', 'shelf_place', 'left_park']),
        DeclareLaunchArgument('table_only', default_value='false',
                              choices=['true', 'false']),
        DeclareLaunchArgument('shelf2_y', default_value='1.25',
                              choices=['1.15', '1.20', '1.25']),
        DeclareLaunchArgument('source_level', default_value='2', choices=LEVELS,
                              description='shelf_1 board the box starts on (1 = lowest)'),
        DeclareLaunchArgument('target_level', default_value='2', choices=LEVELS,
                              description='shelf_2 board the box is placed on (1 = lowest)'),
        DeclareLaunchArgument('world_layout', default_value='classic',
                              choices=['classic', 'compartment'],
                              description='classic: 4-level shelves; compartment: 4x2 cells'),
        DeclareLaunchArgument('source_row', default_value='3', choices=ROWS,
                              description='compartment: shelf 1 source row (1 = top)'),
        DeclareLaunchArgument('source_col', default_value='1', choices=COLS,
                              description='compartment: shelf 1 source column (1 = world -X)'),
        DeclareLaunchArgument('target_row', default_value='3', choices=ROWS,
                              description='compartment: shelf 2 target row (1 = top)'),
        DeclareLaunchArgument('target_col', default_value='1', choices=COLS,
                              description='compartment: shelf 2 target column (1 = world -X)'),
        DeclareLaunchArgument('source_slot', default_value='center', choices=SLOTS,
                              description='shelf_1 slot of the box, seen from the table'),
        DeclareLaunchArgument('target_slot', default_value='center', choices=SLOTS,
                              description='shelf_2 slot for the box, seen from the table'),
        DeclareLaunchArgument('single_process', default_value='false', choices=['true', 'false'],
                              description='Run both arm tasks in one transfer_task process'),
        DeclareLaunchArgument('speed_scale', default_value='1.0',
                              description='Test mode: multiply every motion speed (capped at 1)'),
        DeclareLaunchArgument('finger_effort', default_value='100.0',
                              description='Gazebo finger joint effort limit = squeeze force (N)'),
        DeclareLaunchArgument('free_velocity', default_value='0.7',
                              description='Box-free planned moves: velocity scaling'),
        DeclareLaunchArgument('free_acceleration', default_value='0.40',
                              description='Box-free planned moves: acceleration scaling'),
        DeclareLaunchArgument('carry_velocity', default_value='0.30',
                              description='Planned moves holding the box: velocity scaling'),
        DeclareLaunchArgument('carry_acceleration', default_value='0.10',
                              description='Holding the box: acceleration (box pivots above ~0.2)'),
        DeclareLaunchArgument('carry_angular_velocity', default_value='0.8',
                              description='Holding the box: max hand turn rate (rad/s)'),
        DeclareLaunchArgument('layout', default_value='u_cell', choices=['current', 'u_cell'],
                              description='compartment world: u_cell = shelves facing each '
                                          'other, table between, arms side by side on stands'),
        *[DeclareLaunchArgument(k, default_value=str(v)) for k, v in
          workcell_layout.U_CELL.items()],
        DeclareLaunchArgument('pedestal_height', default_value='-1',
                              description='Hand-off pedestal height (m); -1: 0.08 in u_cell'),
        DeclareLaunchArgument('pedestal_size', default_value='0.06'),
        DeclareLaunchArgument('table_transfer', default_value='auto',
                              choices=['auto', 'pedestal', 'topdown', 'side'],
                              description='Table hand-off: pedestal (level side grasps, auto with '
                                          'a pedestal), topdown (turn during the transfer) or '
                                          'side (turn next to the table)'),
        DeclareLaunchArgument('keep_up_face', default_value='true', choices=['true', 'false'],
                              description='The face that is up at each pick stays up '
                                          '(plans that would flip the box are rejected)'),
        DeclareLaunchArgument('shelf_approach', default_value='ik', choices=['ik', 'search'],
                              description='Right arm to the shelf front: ik (as the left arm to '
                                          'the hand-off) or the former randomized search'),
        DeclareLaunchArgument('carry_linear_velocity', default_value='0.30',
                              description='Holding the box: max hand speed (m/s)'),
        DeclareLaunchArgument('approach_box_padding', default_value='0.025',
                              description='Free approach to the box: planned around the box '
                                          'inflated by this much per side (m)'),
        DeclareLaunchArgument('verify', default_value='fast', choices=['full', 'fast'],
                              description='fast (default): hold/observation windows x0.2; full: original lengths'),
        DeclareLaunchArgument('rigid_grasp', default_value='false', choices=['true', 'false'],
                              description='Test mode: weld the box to the hand while grasped'),
        OpaqueFunction(function=setup),
    ])


def refuse_running_simulation():
    """Stop at once if a Gazebo server or move_group from an earlier run is still alive.

    Gazebo servers sometimes survive their launch (orphaned). A second simulation then shares
    the world name and every ROS topic with it and the new run hangs (controller manager
    unavailable, two boxes, mixed commands)."""
    import subprocess  # noqa: PLC0415
    leftovers = []
    for pattern in ('gz sim', 'moveit_ros_move_group/move_group'):
        out = subprocess.run(['pgrep', '-af', pattern], capture_output=True, text=True).stdout
        leftovers += [line for line in out.splitlines() if line.strip()]
    if leftovers:
        pids = ' '.join(line.split()[0] for line in leftovers)
        raise RuntimeError(
            'Another simulation is still running - close it first:  kill -9 ' + pids + '\n  ' +
            '\n  '.join(line[:120] for line in leftovers))


def setup(context):
    refuse_running_simulation()
    shelf_y = LaunchConfiguration('shelf2_y').perform(context)
    bringup = get_package_share_directory('franka_gazebo_bringup')
    moveit, robot, parameters = moveit_setup(shelf_y)
    table_only = LaunchConfiguration('table_only')
    right_stage = LaunchConfiguration('right_stage')
    left_placed = table_only.perform(context) == 'false'
    if right_stage.perform(context) == 'left_park' and not left_placed:
        raise RuntimeError('left_park requires the left placement stage')
    source_dx = slot_dx(LaunchConfiguration('source_slot').perform(context),
                        shelf_inward(robot, 'shelf_1'))
    target_dx = slot_dx(LaunchConfiguration('target_slot').perform(context),
                        shelf_inward(robot, 'shelf_2'))
    task = {
        'source_shelf': 'shelf_1',
        'source_dx': source_dx, 'target_dx': target_dx,
        'source_level': int(LaunchConfiguration('source_level').perform(context)),
        'target_shelf': 'shelf_2',
        'target_level': int(LaunchConfiguration('target_level').perform(context)),
        'handoff_x': HANDOFF_XY[0], 'handoff_y': HANDOFF_XY[1],
        'cell_inset': CELL_INSET, 'box_size': BOX_SIZE, 'gazebo_z_offset': GAZEBO_Z_OFFSET,
        'speed_scale': float(LaunchConfiguration('speed_scale').perform(context)),
        **{name: float(LaunchConfiguration(name).perform(context))
           for name in ('free_velocity', 'free_acceleration', 'carry_velocity',
                        'carry_acceleration', 'carry_angular_velocity',
                        'carry_linear_velocity')},
        'rigid_grasp': LaunchConfiguration('rigid_grasp').perform(context) == 'true',
        'verify': LaunchConfiguration('verify').perform(context),
        'table_transfer': LaunchConfiguration('table_transfer').perform(context),
        'keep_up_face': LaunchConfiguration('keep_up_face').perform(context) == 'true',
        'shelf_approach': LaunchConfiguration('shelf_approach').perform(context),
        'approach_box_padding': float(LaunchConfiguration('approach_box_padding').perform(context)),
    }
    single_process = LaunchConfiguration('single_process').perform(context) == 'true'
    compartment_mode = LaunchConfiguration('world_layout').perform(context) == 'compartment'
    # U cell (compartment world only): layout values from the launch arguments.
    cell = None
    if compartment_mode and LaunchConfiguration('layout').perform(context) == 'u_cell':
        cell = {k: float(LaunchConfiguration(k).perform(context)) for k in workcell_layout.U_CELL}
        task.update({'handoff_x': cell['handoff_x'], 'handoff_y': cell['handoff_y']})
    height = float(LaunchConfiguration('pedestal_height').perform(context))
    task['pedestal_height'] = (0.08 if cell is not None else 0.0) if height < 0 else height
    task['pedestal_size'] = float(LaunchConfiguration('pedestal_size').perform(context))
    if task['table_transfer'] == 'auto':
        task['table_transfer'] = 'pedestal' if task['pedestal_height'] > 0 else 'topdown'
    world = 'placement.sdf'
    robot_file = ''
    shelf_contact_topic = ('/world/empty/model/fr3_duo_gazebo/link/shelf_2_link/sensor/'
                           'shelf_contacts/contact')
    finger_effort = float(LaunchConfiguration('finger_effort').perform(context))
    if compartment_mode:
        world, robot_file, robot = compartment_scene(context, bringup, moveit, task, left_placed,
                                                     shelf_y, finger_effort, cell)
        shelf_contact_topic = COMPARTMENT_CONTACTS
    elif abs(finger_effort - DEFAULT_FINGER_EFFORT) > 1e-9:
        robot_file = os.path.join(tempfile.mkdtemp(prefix='fr3_classic_'), 'robot.urdf')
        with open(robot_file, 'w') as f:
            f.write(gazebo_robot_xml(bringup, shelf_y, task['rigid_grasp'], finger_effort))
    if abs(finger_effort - DEFAULT_FINGER_EFFORT) > 1e-9:
        print(f'[gripper] finger effort limit {finger_effort:.1f} N per finger', flush=True)
    start = (shelf_cell(robot, task['source_shelf'], task['source_level'], task['source_dx'])
             if left_placed
             else handoff_cell(robot, task))
    spawn = [f'{start[0]:.4f}', f'{start[1]:.4f}',
             f'{start[2] + GAZEBO_Z_OFFSET + SPAWN_DROP:.4f}']
    left_task = Node(package='fr3_cooperative_control', executable='single_arm_pick_test',
                     name='single_arm_pick_test', output='screen',
                     condition=UnlessCondition(table_only),
                     parameters=parameters + [task, {'stage': 'place'}])
    right_task = Node(package='fr3_cooperative_control', executable='right_arm_table_pick',
                      name='right_arm_table_pick', output='screen',
                      parameters=parameters + [task, {'stage': right_stage,
                                                      'left_placed': left_placed}])
    coordinator = Node(package='fr3_cooperative_control', executable='transfer_task',
                       name='transfer_task', output='screen',
                       parameters=parameters + [task, {'right_stage': right_stage,
                                                       'table_only': not left_placed}])

    def after_left(event, context):
        if event.returncode == 0:
            return [LogInfo(msg='LEFT PLACE COMPLETE: checking left-arm parking'),
                    right_task]
        return [LogInfo(msg='TABLE HANDOFF FAILED: left placement failed; right pickup skipped')]

    def start_table_only(context):
        if table_only.perform(context).lower() == 'true':
            return [right_task]
        return []

    def after_right(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='TABLE HANDOFF FAILED: right-arm stage failed')]
        if right_stage.perform(context) == 'left_park':
            return [LogInfo(msg='LEFT PARK SCENARIO PASSED')]
        if right_stage.perform(context) == 'shelf_place':
            marker = ('RIGHT SHELF PLACE SCENARIO PASSED' if
                      table_only.perform(context).lower() == 'true' else
                      'FULL TRANSFER TEST PASSED')
            return [LogInfo(msg=marker)]
        if right_stage.perform(context) == 'shelf_hold':
            marker = ('RIGHT SHELF SCENARIO PASSED' if
                      table_only.perform(context).lower() == 'true' else
                      'TABLE TO SHELF TEST PASSED')
            return [LogInfo(msg=marker)]
        marker = ('RIGHT TABLE PICK SCENARIO PASSED' if
                  table_only.perform(context).lower() == 'true' else 'TABLE HANDOFF TEST PASSED')
        return [LogInfo(msg=marker)]

    # Keep MoveGroup capabilities mapped through executor teardown on Jazzy.
    # https://github.com/moveit/moveit2/issues/3680
    move_group_library = os.path.join(get_package_prefix('moveit_ros_move_group'), 'lib',
                                      'libmoveit_move_group_default_capabilities.so')
    move_group_env = {
        'LD_PRELOAD': [move_group_library, ' ',
                       EnvironmentVariable('LD_PRELOAD', default_value='')]
    } if os.path.isfile(move_group_library) else {}

    weld_bridge = [
        f'/box_weld/{side}/{topic}@{ros}{direction}{gz}'
        for side in ('left', 'right')
        for topic, ros, direction, gz in (
            ('attach', 'std_msgs/msg/Empty', ']', 'gz.msgs.Empty'),
            ('detach', 'std_msgs/msg/Empty', ']', 'gz.msgs.Empty'),
            ('state', 'std_msgs/msg/String', '[', 'gz.msgs.StringMsg'))
    ] if task['rigid_grasp'] else []
    tasks = [coordinator] if single_process else [
        RegisterEventHandler(OnProcessExit(target_action=left_task, on_exit=after_left)),
        RegisterEventHandler(OnProcessExit(target_action=right_task, on_exit=after_right)),
        left_task,
        OpaqueFunction(function=start_table_only),
    ]

    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            bringup, 'launch', 'gazebo_fr3_duo_example.launch.py')),
            launch_arguments={
                'rviz': 'false',
                'world': world,
                'robot_description_file': robot_file,
                'shelf2_y': shelf_y,
                'box_weld': 'true' if task['rigid_grasp'] else 'false',
                'gz_args': PythonExpression([
                    "'-r -s' if '", LaunchConfiguration('headless'), "' == 'true' else '-r'"])
            }.items()),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             additional_env=move_group_env,
             parameters=[moveit.to_dict(), {
                 'use_sim_time': True,
                 'trajectory_execution.allowed_execution_duration_scaling': 15.0,
                 'trajectory_execution.allowed_goal_duration_margin': 30.0}]),
        Node(package='ros_gz_sim', executable='create', name='spawn_target_box',
             output='screen', arguments=[
                 '-world', 'empty', '-name', 'target_box', '-allow_renaming', 'false',
                 '-file', os.path.join(bringup, 'models', 'target_box', 'model.sdf'),
                 '-x', spawn[0], '-y', spawn[1], '-z', spawn[2]]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             arguments=[
                 '/model/target_box/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
                 '/world/empty/model/target_box/link/link/sensor/box_contacts/contact'
                 '@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
                 '/world/empty/model/fr3_duo_gazebo/link/table_link/sensor/table_contacts/contact'
                 '@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
                 shelf_contact_topic + '@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'] +
             weld_bridge,
             remappings=[('/model/target_box/pose', '/target_box/pose'),
                         ('/world/empty/model/target_box/link/link/sensor/box_contacts/contact',
                          '/placement/box_contacts'),
                         ('/world/empty/model/fr3_duo_gazebo/link/table_link/sensor/'
                          'table_contacts/contact', '/placement/table_contacts'),
                         (shelf_contact_topic, '/placement/shelf2_contacts')]),
    ] + tasks
