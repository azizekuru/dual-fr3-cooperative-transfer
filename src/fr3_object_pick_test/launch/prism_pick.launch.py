"""One prism: pick/lift/hold, optionally followed by checked shelf exit and hold."""
import os
import sys
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from prism_scene import generate, legacy_module
from prism_identity import object_binding
import pregrasp_seeds


def setup(context):
    legacy_module().refuse_running_simulation()
    row = int(LaunchConfiguration('source_row').perform(context))
    col = int(LaunchConfiguration('source_col').perform(context))
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    stage = LaunchConfiguration('stage').perform(context)
    profile = LaunchConfiguration('object_profile').perform(context)
    if profile == 'cylinder40' and stage in ('right_shelf_hold', 'right_shelf_probe'):
        raise ValueError('Use the checked shelf search, entry or placement stage for the cylinder.')
    binding = object_binding(LaunchConfiguration('object_id').perform(context))
    left_stage = 'table_place' if stage in ('right_pick', 'right_shelf_hold', 'right_shelf_probe', 'right_shelf_search', 'right_shelf_entry', 'right_shelf_place') else stage
    moveit, parameters, folder, robot, world, model, center, surface = generate(
        row, col, int(LaunchConfiguration('target_row').perform(context)), int(LaunchConfiguration('target_col').perform(context)), binding['object_id'], profile)
    bringup = get_package_share_directory('franka_gazebo_bringup')
    library = os.path.join(get_package_prefix('moveit_ros_move_group'), 'lib', 'libmoveit_move_group_default_capabilities.so')
    env = {'LD_PRELOAD': [library, ' ', EnvironmentVariable('LD_PRELOAD', default_value='')]} if os.path.isfile(library) else {}
    actions = [LogInfo(msg=f'ISOLATED OBJECT PICK ({profile}): r{row}c{col}; scene={folder}; inventory unchanged'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, 'launch/gazebo_fr3_duo_example.launch.py')),
            launch_arguments={'rviz': 'false', 'world': str(world), 'robot_description_file': robot,
                              'shelf2_y': '1.25', 'box_weld': 'false', 'gz_args': '-r -s' if headless else '-r'}.items()),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen', additional_env=env,
             parameters=[moveit.to_dict(), {'use_sim_time': True,
                'trajectory_execution.allowed_execution_duration_scaling': 15.0,
                'trajectory_execution.allowed_goal_duration_margin': 30.0}]),
        Node(package='ros_gz_sim', executable='create', name='spawn_test_prism', output='screen',
             arguments=['-world', 'empty', '-name', binding['object_id'], '-allow_renaming', 'false', '-file', str(model),
                        '-x', str(center[0]), '-y', str(center[1]), '-z', str(center[2]+0.051)]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
            '/compartment/shelf2_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            binding['gazebo_pose_topic']+'@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
            binding['gazebo_contact_topic']+'@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            '/world/empty/model/fr3_duo_gazebo/link/table_link/sensor/table_contacts/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],
             remappings=[(binding['gazebo_pose_topic'], binding['object_pose_topic']),
                         (binding['gazebo_contact_topic'], binding['object_contact_topic']),
                         ('/world/empty/model/fr3_duo_gazebo/link/table_link/sensor/table_contacts/contact', '/placement/table_contacts')]),
        Node(package='fr3_object_pick_test', executable='prism_pick_test', output='screen',
             parameters=parameters + [{'source_center': center, 'support_z': surface,
                                       'stage': left_stage,
                                       'force_timing_fallback': LaunchConfiguration('force_timing_fallback').perform(context)=='true'}])]
    if stage in ('right_pick', 'right_shelf_hold', 'right_shelf_probe', 'right_shelf_search', 'right_shelf_entry', 'right_shelf_place'):
        left_task = actions[-1]
        right_task = Node(package='fr3_object_pick_test', executable='prism_right_pick', output='screen',
                          parameters=parameters + [{key: value for key, value in pregrasp_seeds.right_seeds(pregrasp_seeds.load(), '', '').items() if key == 'default_pregrasp_seeds'}, {'right_stage': {'right_shelf_hold': 'shelf_hold', 'right_shelf_probe': 'shelf_probe', 'right_shelf_search': 'shelf_search', 'right_shelf_entry': 'shelf_entry', 'right_shelf_place': 'shelf_place'}.get(stage, 'pick')}])
        def after_left(event, context):
            if context.is_shutdown:
                return []
            if event.returncode != 0:
                return [LogInfo(msg='PRISM HANDOFF LEFT FAILED: right pickup not started')]
            return [LogInfo(msg='PRISM LEFT PLACE COMPLETE: starting measured right pickup'), right_task]
        actions.insert(0, RegisterEventHandler(OnProcessExit(target_action=left_task, on_exit=after_left)))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('headless', default_value='false', choices=['true','false']),
        DeclareLaunchArgument('object_id', default_value='target_box'),
        DeclareLaunchArgument('object_profile', default_value='prism60', choices=['prism60','cylinder40','cube40']),
        DeclareLaunchArgument('stage', default_value='pick', choices=['pick','retreat','table_hold','table_place','right_pick','right_shelf_hold','right_shelf_probe','right_shelf_search','right_shelf_entry','right_shelf_place']),
        DeclareLaunchArgument('force_timing_fallback', default_value='false', choices=['true','false'],
                             description='Diagnostic: exercise checked alternative timing for entry and lift'),
        DeclareLaunchArgument('source_row', default_value='3', choices=['1','2','3','4']),
        DeclareLaunchArgument('target_row', default_value='3', choices=['1','2','3','4']),
        DeclareLaunchArgument('target_col', default_value='1', choices=['1','2']),
        DeclareLaunchArgument('source_col', default_value='1', choices=['1','2']), OpaqueFunction(function=setup)])
