"""One Gazebo session, arbitrary prepared prism queue, sequential arm stages."""
import hashlib
import json
import math
import os
import sys
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory, get_package_prefix

# Optimizations validated in Gazebo are on by default; FR3_<NAME>=0 turns one off.
def enabled(name):
    return os.environ.get(name, '1') != '0'
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, LogInfo, EmitEvent, TimerAction
from launch.event_handlers import OnProcessExit, OnProcessIO, OnProcessStart, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import pregrasp_seeds
from fr3_task_interface.storage import write_json
from fr3_task_interface.inventory import Inventory, InventoryError
from fr3_task_interface.objects import transfer_profile
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from prism_scene import carry_parameters, cell_center, generate, legacy_module
from prism_identity import object_binding
from light_gui import prepare_view
from prism_queue_scene import idle_objects
from prism_queue_scene import queue_inventory, scene_objects, object_model


def setup(context):
    seeds = pregrasp_seeds.load()
    print(f"PREGRASP SEEDS: {'recorded seeds in use' if pregrasp_seeds.enabled() else 'disabled (FR3_PREGRASP_SEEDS=0); every task searches from scratch'}")
    legacy = legacy_module();legacy.refuse_running_simulation()
    source = Path(LaunchConfiguration('state').perform(context)).expanduser().resolve()
    report = Path(LaunchConfiguration('report').perform(context)).expanduser().resolve()
    final_state = report.with_suffix('.state.json')
    if report.suffix != '.json' or report.exists() or final_state.exists() or source in (report,final_state):
        raise ValueError('Choose a new .json report path, distinct from the input inventory.')
    task_id = LaunchConfiguration('task_id').perform(context)
    source_bytes = source.read_bytes();inventory,tasks = queue_inventory(json.loads(source_bytes), task_id)
    shutdown_on_success = LaunchConfiguration('shutdown_on_success').perform(context) == 'true'
    live = LaunchConfiguration('live').perform(context) == 'true'
    reuse_shelf_route = LaunchConfiguration('reuse_checked_shelf_route').perform(context) == 'true'
    faster_transit = LaunchConfiguration('faster_shelf_transit').perform(context) == 'true'
    reduce_timing = LaunchConfiguration('reduce_shelf_timing_points').perform(context) == 'true'
    faster_free = LaunchConfiguration('faster_free_motion').perform(context) == 'true'
    speed_stage1 = LaunchConfiguration('speed_stage1').perform(context) == 'true'
    faster_carry = LaunchConfiguration('faster_carry').perform(context) == 'true'
    carry_stage3 = LaunchConfiguration('carry_stage3').perform(context) == 'true'
    carry_stage2 = LaunchConfiguration('carry_stage2').perform(context) == 'true'
    carry_scale_10 = LaunchConfiguration('carry_scale_10').perform(context) == 'true'
    if sum((carry_stage2, carry_stage3, faster_carry, carry_scale_10)) > 1:
        raise ValueError('Select only one carry profile')
    direct_cube = LaunchConfiguration('direct_cube').perform(context) == 'true'
    direct_cylinder = LaunchConfiguration('direct_cylinder').perform(context) == 'true'
    direct_prism = LaunchConfiguration('direct_prism').perform(context) == 'true'
    paired_direct = LaunchConfiguration('paired_direct').perform(context) == 'true'
    verify_mode = LaunchConfiguration('verify').perform(context)
    reduce_table_timing_points = LaunchConfiguration('reduce_table_timing_points').perform(context) == 'true'
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    coordinated_parking = LaunchConfiguration('coordinated_parking').perform(context) == 'true'
    staged_left = LaunchConfiguration('staged_left').perform(context) == 'true'
    defer_table_plan = LaunchConfiguration('defer_table_plan').perform(context) == 'true'
    occupied_table_probe = LaunchConfiguration('occupied_table_probe').perform(context) == 'true'
    clear_occupied_table = LaunchConfiguration('clear_occupied_table').perform(context) == 'true'
    overlap = LaunchConfiguration('overlap').perform(context) == 'true'
    pipeline = LaunchConfiguration('pipeline').perform(context) == 'true'
    early = LaunchConfiguration('early_table').perform(context) == 'true'
    adaptive_gate = (early and verify_mode == 'fast' and
                     os.environ.get('FR3_PROFILE_ADAPTIVE_GATE') == '1')
    prewarm_gate = (adaptive_gate and overlap and not live and not occupied_table_probe
                    and not clear_occupied_table and os.environ.get('FR3_PROFILE_PREWARM_GATE') == '1')
    waiting_gates = set()
    if paired_direct and not (pipeline and (direct_cube or direct_cylinder or direct_prism)):
        raise ValueError('Paired direct approach requires pipeline and a direct shape option')
    if early and not pipeline:
        raise ValueError('Early table approach requires pipeline mode')
    if pipeline and (not overlap or staged_left or any(t['object_profile'] not in ('prism60','cube40','cylinder40') for t in tasks)):
        raise ValueError('Pipeline requires overlap and supported objects without staged_left.')
    if overlap:
        if live or occupied_table_probe or len(tasks) < 2:
            raise ValueError('Overlap requires a prepared queue of at least two tasks.')
        coordinated_parking = True
    if live and (shutdown_on_success or staged_left or occupied_table_probe):
        raise ValueError('Live sessions require the standard sequential transfer.')
    if staged_left and not coordinated_parking:
        raise ValueError('staged_left requires coordinated_parking:=true')
    if defer_table_plan and not staged_left:
        raise ValueError('defer_table_plan requires staged_left:=true')
    if occupied_table_probe and (not defer_table_plan or len(tasks) != 1):
        raise ValueError('occupied_table_probe requires deferred planning and exactly one prepared task')
    if clear_occupied_table and not occupied_table_probe:
        raise ValueError('clear_occupied_table requires occupied_table_probe:=true')
    if occupied_table_probe and tasks[0]['object_profile'] != 'prism60':
        raise ValueError('The occupied-table fixture experiment requires a prism task.')
    session = uuid.uuid4().hex;start = time.monotonic()
    epoch = time.time()
    status = {'mode':'sequential_single_session','session_id':session,'status':'starting',
              'task_count':len(tasks),'completed':0,'stage_events':[],
              'tasks':[{key:t[key] for key in ('id','object_id','object_profile','source','target')} for t in tasks],
              'input_sha256':hashlib.sha256(source_bytes).hexdigest()}
    status['coordinated_parking'] = coordinated_parking
    if overlap:
        status['mode'] = 'paired_pickups'
        status['pipeline'] = pipeline
        status['early_table'] = early
    status['staged_left'] = staged_left
    status.update(defer_table_plan=defer_table_plan,occupied_table_probe=occupied_table_probe)
    status['clear_occupied_table'] = clear_occupied_table
    status['reuse_checked_shelf_route'] = reuse_shelf_route
    status['faster_shelf_transit'] = faster_transit
    status['reduce_shelf_timing_points'] = reduce_timing
    status['faster_free_motion'] = faster_free
    status['speed_stage1'] = speed_stage1
    status['faster_carry'] = faster_carry
    status['carry_stage3'] = carry_stage3
    status['carry_stage2'] = carry_stage2
    status['carry_scale_10'] = carry_scale_10
    status['direct_cube'] = direct_cube
    status['direct_cylinder'] = direct_cylinder
    status['direct_prism'] = direct_prism
    status['paired_direct'] = paired_direct
    status['verify'] = verify_mode
    status['reduce_table_timing_points'] = reduce_table_timing_points
    def persist():
        status['elapsed_s'] = round(time.monotonic()-start,3)
        status['clock_elapsed_s'] = round(time.time()-epoch,3)
        status['clock_disagreement_s'] = round(status['elapsed_s']-status['clock_elapsed_s'],3)
        write_json(final_state,inventory.data);write_json(report,status)
    first = tasks[0]
    moveit,_,folder,robot,world,_,_,_ = generate(int(first['source'][3]),int(first['source'][5]),int(first['target'][3]),int(first['target'][5]),first['object_id'],first['object_profile'])
    cfg = legacy.workcell_layout.shelf_config(legacy.compartment.load_config(get_package_share_directory('fr3_cooperative_control')),dict(legacy.workcell_layout.U_CELL))
    records = scene_objects(inventory.data,cfg)
    geometry=carry_parameters(legacy,moveit.robot_description['robot_description'],dict(legacy.workcell_layout.U_CELL))
    clearance_target = None
    if occupied_table_probe:
        from fr3_task_interface.objects import definition
        fixture='occupied_table_fixture'
        if fixture in inventory.data['objects']:
            raise ValueError('Fixture ID collides with inventory')
        binding=object_binding(fixture)
        records.append({'object_id':fixture,'cell':'table_fixture','spec':definition('prism60'),
            'center':geometry['place_center'],'surface':geometry['place_surface'],'shelf_link':'table_link',
            'yaw':-math.pi/2 if clear_occupied_table else 0.0,
            'pose_topic':binding['object_pose_topic'],'contact_topic':binding['object_contact_topic']})
        if clear_occupied_table:
            clearance_target = next((cell for cell in ('s2r3c2','s2r3c1')
                if cell != first['target'] and inventory.data['cells'][cell]['state'] == 'empty'),None)
            if clearance_target is None:
                raise ValueError('Table clearance needs a free row 3 target distinct from the queued target')
            status['clearance_target'] = clearance_target
    template = Path(get_package_share_directory('franka_gazebo_bringup'))/'models/target_box/model.sdf'
    library = os.path.join(get_package_prefix('moveit_ros_move_group'),'lib','libmoveit_move_group_default_capabilities.so')
    env = {'LD_PRELOAD':[library,' ',EnvironmentVariable('LD_PRELOAD',default_value='')]} if os.path.isfile(library) else {}
    bringup = get_package_share_directory('franka_gazebo_bringup')
    gz_args = '-r -s' if headless else '-r'
    if not headless and os.environ.get('FR3_PROFILE_LIGHT_GUI') == '1':
        config = Path(get_package_prefix('gz_sim_vendor')) / 'opt/gz_sim_vendor/share/gz/gz-sim8/gui/gui.config'
        view = prepare_view(world, config)
        gz_args += f' --gui-config {view}'
        print(f'LIGHT GUI CONFIG: {view}', flush=True)
    actions = [LogInfo(msg=f'SEQUENTIAL QUEUE START: session={session} tasks={len(tasks)} objects={len(records)}; one Gazebo session'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup,'launch/gazebo_fr3_duo_example.launch.py')),
            launch_arguments={'rviz':'false','world':str(world),'robot_description_file':robot,'shelf2_y':'1.25','box_weld':'false','gz_args':gz_args}.items()),
        Node(package='moveit_ros_move_group',executable='move_group',output='screen',additional_env=env,
             parameters=[moveit.to_dict(),{'use_sim_time':True,'trajectory_execution.allowed_execution_duration_scaling':15.,'trajectory_execution.allowed_goal_duration_margin':30.}])]
    bridge_args = ['/compartment/shelf2_contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
        '/world/empty/model/fr3_duo_gazebo/link/table_link/sensor/table_contacts/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts']
    remaps = [('/world/empty/model/fr3_duo_gazebo/link/table_link/sensor/table_contacts/contact','/placement/table_contacts')]
    idle = idle_objects(records, tasks, enabled=os.environ.get('FR3_PROFILE_IDLE') == '1',
                        live=live, probe=occupied_table_probe)
    omit_idle_contacts = (bool(idle) and not clear_occupied_table and
                          os.environ.get('FR3_PROFILE_OMIT_IDLE_CONTACTS') == '1')
    status['idle_contacts_omitted'] = []
    if idle:
        status['idle_pose_25hz'] = sorted(idle)
        print(f'IDLE POSE 25 Hz: {sorted(idle)}',flush=True)
    for record in records:
        binding = object_binding(record['object_id']);model_file = folder/(record['object_id']+'.sdf')
        passive = record['object_id'] in idle
        ET.ElementTree(object_model(template,record,idle=passive,
                                    omit_idle_contacts=omit_idle_contacts)).write(model_file)
        if passive and omit_idle_contacts:
            status['idle_contacts_omitted'].append(record['object_id'])
        center = record['center']
        actions.append(Node(package='ros_gz_sim',executable='create',name='spawn_'+record['object_id'],output='screen',
            arguments=['-world','empty','-name',record['object_id'],'-allow_renaming','false','-file',str(model_file),
                       '-x',str(center[0]),'-y',str(center[1]),'-z',str(center[2]+.051),
                       '-Y',str(record.get('yaw',0.0))]))
        bridge_args.append(binding['gazebo_pose_topic']+'@geometry_msgs/msg/PoseStamped[gz.msgs.Pose')
        remaps.append((binding['gazebo_pose_topic'],binding['object_pose_topic']))
        if not passive:
            bridge_args.append(binding['gazebo_contact_topic']+'@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts')
            remaps.append((binding['gazebo_contact_topic'],binding['object_contact_topic']))
    actions.append(Node(package='ros_gz_bridge',executable='parameter_bridge',output='screen',arguments=bridge_args,remappings=remaps))
    expected = {r['object_id']:r for r in records}
    paired_action = f'/prism_queue/session_{session}/paired_motion'
    # Zone lock (opt-in, with park overlap): the arms move independently. The
    # executor drives both arm controllers, every motion goes through it, and
    # the shared table is guarded by the coordinator gates, which wait for the
    # right object to leave the table instead of requiring the right arm to stop.
    zone_lock = (overlap and coordinated_parking and os.environ.get('FR3_PARK_OVERLAP') == '1'
                 and os.environ.get('FR3_ZONE_LOCK') == '1')
    status['zone_lock'] = zone_lock
    # Realistic speed (opt-in): faster free and carry motions within real FR3
    # limits, and a 5 cm arm-to-arm stop distance in zone-lock mode.
    real_speed = os.environ.get('FR3_REAL_SPEED') == '1'
    # Early release (opt-in, with zone lock and the two-phase table permit):
    # the left arm releases on the pedestal as soon as the previous right
    # object has left the table, instead of after the right arm has finished
    # its shelf placement. The next right actor then starts only after the
    # previous right actor has exited, so one right actor drives the arm.
    early_release = zone_lock and early and os.environ.get('FR3_EARLY_RELEASE') == '1'
    status['early_release'] = early_release
    if early_release:
        print('EARLY RELEASE: the left arm releases once the previous right object is clear of the table', flush=True)
    right_done, right_pending = set(), set()
    # Short checks (opt-in): halved hold/support windows (fast verification
    # only) and at most 250 ms of finger settling.
    short_checks = os.environ.get('FR3_SHORT_CHECKS') == '1'
    status['short_checks'] = short_checks
    if short_checks:
        print('SHORT CHECKS: hold 0.3 s, support 0.15 s, finger settle <= 250 ms', flush=True)
    status['real_speed'] = real_speed
    if real_speed:
        print('REAL SPEED: free 0.55/0.70, carry 0.30 m/s, 0.15 m/s2 and 0.4 rad/s, arm stop distance 5 cm', flush=True)
    solo = {'queue_solo_action': paired_action} if zone_lock else {}
    if zone_lock:
        print('ZONE LOCK: arms move independently; the shared table is guarded by the gates', flush=True)
    if overlap:
        actions.append(Node(package='fr3_object_pick_test', executable='prism_queue_motion_executor',
                            name='paired_motion', output='screen', parameters=[moveit.to_dict(),
                            {'use_sim_time': True, 'queue_motion_action': paired_action, 'independent': zone_lock,
                             'stop_distance': .05 if real_speed else .01}]))
    left_nodes,right_nodes,park_nodes = [],[],[]
    # Park overlap (opt-in): start the next right and left actors together with
    # the left park. They plan assuming the left arm at ready and wait for the
    # physically verified park before their first motion.
    park_overlap = coordinated_parking and os.environ.get('FR3_PARK_OVERLAP') == '1'
    status['park_overlap'] = park_overlap
    # Direct left transit (opt-in, with park overlap): between two left tasks
    # the park ends at the next task's recorded pregrasp instead of ready.
    # Without a recorded pose, or when that route fails, it parks at ready.
    direct_transit = park_overlap and os.environ.get('FR3_DIRECT_LEFT_TRANSIT') == '1'
    status['direct_left_transit'] = direct_transit
    # Early park (opt-in, with park overlap): each park actor starts with its
    # left task, plans from the shared table-retreat end joints while the left
    # actor retreats and verifies, and moves once the left task has passed.
    early_park = park_overlap and os.environ.get('FR3_EARLY_PARK') == '1'
    status['early_park'] = early_park
    def early_park_files(index):
        if not early_park:
            return {}
        return {'retreat_joints_file': str(folder/f'left_retreat_{index}.txt'),
                'left_done_file': str(folder/f'left_done_{index}')}
    # The park actor is started late, when its left task begins seating the
    # object on the pedestal (~10 s before the retreat), so it does not load
    # the machine during the whole left task. If that line is never seen, it
    # starts after the left task as before.
    park_started, left_output = set(), {}
    def start_park_early(index, event):
        if index in park_started:
            return []
        text = left_output.get(index, '') + event.text.decode(errors='ignore')
        left_output[index] = text[-300:]
        if 'PRISM SEAT step=0 ' not in text:
            return []
        park_started.add(index)
        return [LogInfo(msg=f'EARLY PARK START: task {index+1}; left seating began'), park_nodes[index]]
    def transit_pose(index):
        if not direct_transit or not 0 <= index < len(tasks):
            return {}
        pose = pregrasp_seeds.left_seed(seeds, tasks[index]['object_profile'], tasks[index]['source']).get('pregrasp_seed')
        return {'left_park_target': pose} if pose else {}
    stage_starts = {}
    gate_services = [f'/prism_queue/session_{session}/task_{i}/continue_to_table' for i in range(len(tasks))]
    gate_passed = set()
    def measure_start(node, stage, index):
        def mark_start(event, context):
            stage_starts[stage, index] = time.monotonic()
            return []
        return RegisterEventHandler(OnProcessStart(target_action=node, on_start=mark_start))

    def record_stage(stage, index, event):
        key = 'after_task' if stage == 'verify' else 'task'
        record = {'stage':stage,key:index,'exit_code':event.returncode}
        began = stage_starts.pop((stage, index), None)
        if began is not None:
            record['wall_s'] = round(time.monotonic()-began, 3)
            record['start_offset_s'] = round(began-start, 3)
        status['stage_events'].append(record)

    staging = {}
    pedestal_wait = {}
    def make_actors(index, task):
        paired_left = overlap and index > 0
        paired_right = overlap and index + 1 < len(tasks)
        forecast = {}
        if paired_left:
            previous = tasks[index-1]
            target = previous['target']
            height = expected[previous['object_id']]['spec']['dimensions_m'][2]
            destination, _ = cell_center(cfg, 2, int(target[3]), int(target[5]), height)
            forecast = {'previous_object': previous['object_id'], 'previous_destination': destination}
        _,params,_,_,_,_,center,surface = generate(int(task['source'][3]),int(task['source'][5]),int(task['target'][3]),int(task['target'][5]),task['object_id'],task['object_profile'])
        params = params + [{'faster_free_motion': faster_free, 'fast_verify': verify_mode == 'fast',
                            'faster_grasp_entry': os.environ.get('FR3_PROFILE_ENTRY') == '1',
                            'two_speed_grasp_entry': enabled('FR3_TWO_SPEED_ENTRY'),
                            'geometry_rehearsal': enabled('FR3_GEOMETRY_REHEARSAL'),
                            'null_space_fallback': enabled('FR3_NULLSPACE_FALLBACK'),
                            'adaptive_free_speed': enabled('FR3_ADAPTIVE_FREE_SPEED'),
                            'partial_free_speed': os.environ.get('FR3_PARTIAL_FREE_SPEED') == '1',
                            'preview_transit': not live and not occupied_table_probe and os.environ.get('FR3_PROFILE_PREVIEW_TRANSIT') == '1',
                            'preview_entry': not live and not occupied_table_probe and os.environ.get('FR3_PROFILE_PREVIEW_ENTRY') == '1',
                            'reduce_turn_timing': not live and not occupied_table_probe and os.environ.get('FR3_PROFILE_TURN_TIMING') == '1',
                            'adaptive_fingers': not live and not occupied_table_probe and os.environ.get('FR3_PROFILE_FINGERS') == '1',
                            'two_step_seating': not live and not occupied_table_probe and os.environ.get('FR3_PROFILE_TWO_STEP') == '1',
                            'adaptive_seating': not live and not occupied_table_probe and os.environ.get('FR3_PROFILE_SEATING') == '1',
                            'faster_pick_lift': os.environ.get('FR3_PROFILE_PICK_LIFT') == '1',
                            'compact_route_buffers': os.environ.get('FR3_PROFILE_COMPACT_ROUTES') == '1',
                            'faster_empty_retreat': os.environ.get('FR3_PROFILE_EMPTY_RETREAT') == '1',
                            'speed_stage1': speed_stage1, 'faster_carry': faster_carry,
                            'carry_stage2': carry_stage2, 'carry_stage3': carry_stage3,
                            'carry_scale_10': carry_scale_10,
                            'real_speed': real_speed,
                            'short_checks': short_checks,
                            'plain_routes_first': os.environ.get('FR3_PLAIN_ROUTES_FIRST') == '1',
                            'left_preplan': os.environ.get('FR3_LEFT_PREPLAN') == '1'}]
        if pipeline and paired_left:
            # Use the same height-dependent targets as the left motion node.
            carry = next(p for p in params if isinstance(p,dict) and 'carry_target' in p)
            tx, ty, tz = carry['carry_target']
            px, py, pz = carry['place_center']
            pedestal_wait[index] = [px, py, pz+.02]
            start_y = center[1] + .12
            # Realistic speed (opt-in) keeps 8 cm more distance from the right
            # arm, which passes this point while the left arm waits in
            # zone-lock mode (it came within 2 cm at 0.14 m).
            stop_y = geometry['carry_table_center'][1] - geometry['carry_table_size'][1]/2 - (.22 if real_speed else .14)
            if not start_y < stop_y < ty:
                raise ValueError('Invalid pipeline staging geometry')
            staging[index] = [center[0] + (tx-center[0])*(stop_y-start_y)/(ty-start_y), stop_y, tz]
            forecast['pipeline_stop'] = staging[index]
        if paired_left:
            forecast.update(pregrasp_seeds.left_seed(seeds, task['object_profile'], task['source']))
        left_nodes.append(Node(package='fr3_object_pick_test',executable='prism_pick_test',name=f'queue_left_{index}',output='screen',
            parameters=params+[{'source_center':center,'support_z':surface,'stage':'table_place','force_timing_fallback':False,
                                'reduce_table_timing_points':reduce_table_timing_points,
                                'reduce_alignment_timing':os.environ.get('FR3_PROFILE_ALIGN_TIMING') == '1',
                                'adaptive_across_timing':os.environ.get('FR3_PROFILE_ACROSS_TIMING') == '1',
                                'pause_before_table':staged_left or paired_left,'defer_table_plan':defer_table_plan or paired_left,
                                'queue_motion_action':paired_action if paired_left else '',
                                'early_table':early and paired_left,
                                'adaptive_gate':adaptive_gate and paired_left,
                                'object_limited_timing':enabled('FR3_LEFT_OBJECT_TIMING'),
                                'faster_shelf_exit':os.environ.get('FR3_PROFILE_SHELF_EXIT') == '1',
                                'faster_table_align':os.environ.get('FR3_PROFILE_ALIGN') == '1',
                                'table_align_060':os.environ.get('FR3_PROFILE_ALIGN') == '2',
                                'table_align_080':os.environ.get('FR3_PROFILE_ALIGN') == '3',
                                'table_wait_seconds':600 if paired_left else (480 if clear_occupied_table else 60),
                                'plan_during_left_park':park_overlap and paired_left,
                                **({'retreat_joints_file':early_park_files(index)['retreat_joints_file']} if early_park else {}),
                                **(transit_pose(index) if paired_left else {}),
                                'table_gate_service':gate_services[index], **forecast, **solo}]))
        right_seed = pregrasp_seeds.right_seeds(seeds, task['object_profile'], task['target'])
        right_nodes.append(Node(package='fr3_object_pick_test',executable='prism_right_pick',name=f'queue_right_{index}',output='screen',
            parameters=params+[right_seed,{'right_stage':'shelf_place','external_left_parking':coordinated_parking,
                                'queue_motion_action':paired_action if paired_right else '',
                                'pipeline_carry':pipeline and paired_right,
                                'direct_cube':direct_cube,
                                'direct_cylinder':direct_cylinder,
                                'direct_prism':direct_prism,
                                'paired_direct':paired_direct and paired_right,
                                'early_table':early and paired_right,
                                'faster_shelf_transit':faster_transit,
                                'reduce_shelf_timing_points':reduce_timing,
                                'reduce_wrist_timing':os.environ.get('FR3_PROFILE_WRIST_TIMING') == '1',
                                'reuse_checked_shelf_route':reuse_shelf_route,
                                'direct_right_approach':enabled('FR3_DIRECT_RIGHT_APPROACH'),
                                'reduce_route_timing':enabled('FR3_REDUCE_ROUTE_TIMING'),
                                'object_limited_timing':enabled('FR3_OBJECT_TIMING'),
                                'plan_during_left_park':park_overlap, **transit_pose(index+1), **solo,
                                **({'left_park_done_file':str(folder/f'left_park_done_{index}')} if zone_lock else {})}]))
        park_nodes.append(Node(package='fr3_object_pick_test',executable='prism_left_park',name=f'queue_park_{index}',output='screen',
            parameters=params+[{'right_stage':'pick', **transit_pose(index+1), **early_park_files(index), **solo}]))
    def fail(reason):
        status['status'] = 'failed';status['failure'] = reason
        current = status.get('current_task')
        if current and next(t for t in inventory.data['tasks'] if t['id']==current)['status']=='running':
            inventory.fail(current,session,reason)
        if status.get('prefetched_task'):
            pending = next(t for t in inventory.data['tasks'] if t['id']==status['prefetched_task'])
            if pending['status'] == 'prepared':
                pending.update(status='failed',scene_id=session,failure=reason)
                inventory.data['cells'][pending['source']] = {'state':'unknown','object_id':None}
                inventory.data['revision'] += 1
        if clearance_target and status.get('clearance_started'):
            inventory.data['cells'][clearance_target] = {'state':'unknown','object_id':None}
        inventory.data['needs_reconciliation'] = True
        persist()
        return [LogInfo(msg='SEQUENTIAL QUEUE FAILED: '+reason),EmitEvent(event=Shutdown(reason=reason))]
    def begin(index):
        task = tasks[index];inventory.start(task['id'],session)
        status.update(status='running',current_task=task['id']);persist()
        result = [LogInfo(msg=f"QUEUE TASK START: {index+1}/{len(tasks)} {task['object_id']} ({task['object_profile']}) {task['source']} -> {task['target']}")]
        if staged_left:
            result += start_gate(index, clearance_object=fixture if clear_occupied_table else None)
        return result+[left_nodes[index]]
    def wait_for_request(context):
        if context.is_shutdown:
            return []
        request_path = report.with_name('request.json')
        if not request_path.exists():
            return [TimerAction(period=.5, actions=[OpaqueFunction(function=wait_for_request)])]
        request = json.loads(request_path.read_text(encoding='utf-8'))
        request_path.unlink()
        if request.get('close') is True:
            status['status'] = 'succeeded'
            persist()
            return [EmitEvent(event=Shutdown(reason='Live Gazebo session closed'))]
        candidate = Inventory(inventory.data)
        try:
            task = candidate.prepare(request['source'], request['target'])
            task['object_profile'] = transfer_profile(candidate.data['objects'][task['object_id']])
        except (InventoryError, ValueError, KeyError) as error:
            status.update(request_id=request['id'], request_error=str(error))
            persist()
            return wait_for_request(context)
        index = len(tasks)
        gate_services.append(f'/prism_queue/session_{session}/task_{index}/continue_to_table')
        make_actors(index, task)
        inventory.data = candidate.data
        tasks.append(task)
        status['tasks'].append({key:task[key] for key in ('id','object_id','object_profile','source','target')})
        status.update(task_count=len(tasks), request_id=request['id'], request_error=None)
        return actor_handlers(index)+begin(index)
    def start_gate(index, clearance_object=None, approach=False, prewarm=False, release_early=False):
        suffix = 'approach' if approach else ('check' if clearance_object else 'permit')
        manifest = folder/f'table_gate_{index}_{suffix}.json'
        if prewarm:
            # Only after_right publishes this task's final scene, after a successful exit.
            if manifest.exists() or index in waiting_gates:
                raise RuntimeError('Duplicate release gate')
            waiting_gates.add(index)
            return launch_gate(index,suffix,manifest,after_table_gate,['--await-service',gate_services[index]])
        extra = {}
        if approach:
            previous = tasks[index-1]
            target = previous['target']
            height = expected[previous['object_id']]['spec']['dimensions_m'][2]
            destination,_ = cell_center(cfg,2,int(target[3]),int(target[5]),height)
            extra = {'right_held':previous['object_id'], 'right_entry':[*destination[:2],destination[2]+.04]}
        elif early:
            extra = {'above_pedestal':pedestal_wait[index]}
            if release_early:
                # The previous right object may still be carried; the gate
                # waits until it is clear of the table.
                extra['right_held'] = tasks[index-1]['object_id']
        write_json(manifest,{'object_id':tasks[index]['object_id'],'service':gate_services[index]+('/approach' if approach else ''),
            'objects':list(expected.values()),'table_center':geometry['carry_table_center'],'table_size':geometry['carry_table_size'],
            'adaptive_gate':adaptive_gate and not clearance_object and index > 0,
            'clearance_object':clearance_object,'pipeline_stop':staging.get(index),'independent':zone_lock,**extra})
        if suffix == 'permit' and index in waiting_gates:
            waiting_gates.remove(index)
            return []
        callback = after_approach if approach else (after_clearance_check if clearance_object else after_table_gate)
        return launch_gate(index,suffix,manifest,callback,[])
    def launch_gate(index,suffix,manifest,callback,extra_args):
        gate = Node(package='fr3_object_pick_test',executable='left_table_gate.py',name=f'queue_table_gate_{index}_{suffix}',
            output='screen',arguments=['--manifest',str(manifest)]+extra_args,parameters=[{'use_sim_time':True}])
        return [RegisterEventHandler(OnProcessExit(target_action=gate,on_exit=lambda event,ctx:callback(index,event,ctx))),gate]
    def after_approach(index,event,context):
        if context.is_shutdown:return []
        status['stage_events'].append({'stage':'table_approach','task':index,'exit_code':event.returncode})
        if event.returncode != 0:return fail(f'Table approach denied for task {index+1}')
        persist()
        if early_release:
            return [LogInfo(msg=f'TABLE APPROACH VERIFIED: task {index+1}; early release gate waits for a clear table')]+\
                start_gate(index,release_early=True)
        actions = [LogInfo(msg=f'TABLE APPROACH VERIFIED: task {index+1}; release still blocked')]
        if prewarm_gate and index not in gate_passed and not (folder/f'table_gate_{index}_permit.json').exists():
            actions += start_gate(index,prewarm=True)
        return actions
    def after_clearance_check(index,event,context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return fail('Could not verify held left prism before table clearance')
        task = tasks[index]
        _,params,*_ = generate(int(task['source'][3]),int(task['source'][5]),3,int(clearance_target[5]),fixture)
        params = params + [{'faster_free_motion': faster_free, 'fast_verify': verify_mode == 'fast',
                            'speed_stage1': speed_stage1, 'faster_carry': faster_carry}]
        right = Node(package='fr3_object_pick_test',executable='prism_right_pick',name='queue_right_clearance',output='screen',
            parameters=params+[pregrasp_seeds.right_seeds(seeds, task['object_profile'], task['target']),
                               {'right_stage':'shelf_place',
                               'external_left_parking':True,'waiting_left_object':task['object_id']}])
        status['clearance_started'] = True
        persist()
        return [RegisterEventHandler(OnProcessExit(target_action=right,on_exit=lambda e,c:after_clearance(index,e,c))),right]
    def after_clearance(index,event,context):
        if context.is_shutdown:
            return []
        status['stage_events'].append({'stage':'clear_table','task':index,'exit_code':event.returncode})
        if event.returncode != 0:
            return fail('Right arm failed to clear the table')
        center,surface = cell_center(cfg,2,3,int(clearance_target[5]),.035)
        expected[fixture].update(cell=clearance_target,center=center,surface=surface,shelf_link='shelf_2_link',yaw=0.0)
        persist()
        return start_gate(index)
    def after_table_gate(index,event,context):
        if context.is_shutdown:return []
        status['stage_events'].append({'stage':'left_table_gate','task':index,'exit_code':event.returncode})
        if event.returncode != 0:return fail(f'Left table gate failed for task {index+1}')
        gate_passed.add(index)
        if overlap and index > 0 and not early_release:
            previous = tasks[index-1]
            inventory.succeed(previous['id'],session,source_empty=True,target_object_id=previous['object_id'])
            inventory.start(tasks[index]['id'],session)
            status.update(completed=index,current_task=tasks[index]['id'],prefetched_task=None)
        persist()
        return [LogInfo(msg=f'QUEUE LEFT TABLE GATE COMPLETE: task {index+1}')]
    def verify_node(index):
        manifest = folder/f'verify_{index}.json'
        write_json(manifest,{'objects':list(expected.values())})
        return Node(package='fr3_object_pick_test',executable='queue_scene_verify.py',name=f'queue_verify_{index}',output='screen',
                    arguments=['--manifest',str(manifest)],parameters=[{'use_sim_time':True}])
    def verification_done(index,event,context):
        if context.is_shutdown:
            return []
        record_stage('verify',index,event)
        if event.returncode != 0:
            return fail(f'Physical scene verification failed after task {index}')
        if index:
            task = tasks[index-1]
            inventory.succeed(task['id'],session,source_empty=True,target_object_id=task['object_id'])
            if clearance_target:
                inventory.data['objects'][fixture] = expected[fixture]['spec']
                inventory.data['cells'][clearance_target] = {'state':'occupied','object_id':fixture}
            inventory.validate();status.update(completed=index,current_task=None);persist()
        if index == len(tasks):
            if live:
                status['status'] = 'idle'
                persist()
                return [LogInfo(msg=f'LIVE QUEUE READY: {index} verified transfers'),
                        TimerAction(period=.5, actions=[OpaqueFunction(function=wait_for_request)])]
            status.update(status='succeeded',current_task=None);persist()
            result = [LogInfo(msg=f'SEQUENTIAL QUEUE PASSED: {index}/{len(tasks)} tasks; single Gazebo session; objects verified')]
            if shutdown_on_success:
                result.append(EmitEvent(event=Shutdown(reason='Simulation transfer verified')))
            return result
        return begin(index)
    def after_left(index,event,context):
        if context.is_shutdown:
            return []
        record_stage('left',index,event);persist()
        if event.returncode != 0:
            return fail(f'Left stage failed for task {index+1}')
        if (staged_left or (overlap and index > 0)) and index not in gate_passed:
            return fail(f'Left stage ended without coordinator gate confirmation for task {index+1}')
        if early_park:
            # The park actor is already running with its preplanned route.
            (folder/f'left_done_{index}').write_text('passed\n')
            late = [] if index in park_started else [park_nodes[index]]
            park_started.add(index)
            return [LogInfo(msg=f'QUEUE LEFT COMPLETE: task {index+1}; early park released')]+late+start_after_park(index)
        if park_overlap:
            actions = [LogInfo(msg=f'QUEUE LEFT COMPLETE: task {index+1}; park overlaps the next actors'),park_nodes[index]]
            return actions+start_after_park(index)
        return [LogInfo(msg=f'QUEUE LEFT COMPLETE: task {index+1}'),park_nodes[index] if coordinated_parking else right_nodes[index]]
    def start_after_park(index):
        if overlap and index+1 < len(tasks):
            status['prefetched_task'] = tasks[index+1]['id']
            persist()
            right = [right_nodes[index]]
            if early_release and index > 0 and index-1 not in right_done:
                right_pending.add(index);right = []
            return [LogInfo(msg=f'PAIRED PICKUP: left task {index+2}, right task {index+1}'+
                            (' (right waits for the previous right actor)' if not right else ''))] + \
                    right + [left_nodes[index+1]] + (start_gate(index+1,approach=True) if early else [])
        if early_release and index > 0 and index-1 not in right_done:
            right_pending.add(index)
            return [LogInfo(msg=f'QUEUE PARK COMPLETE: task {index+1}; right actor waits for the previous right actor')]
        return [LogInfo(msg=f'QUEUE PARK COMPLETE: task {index+1}; starting right actor'),right_nodes[index]]
    def after_park(index,event,context):
        if context.is_shutdown:
            return []
        record_stage('park_left',index,event);persist()
        if event.returncode != 0:
            return fail(f'Coordinator left parking failed for task {index+1}')
        if zone_lock:
            # The park actor verified the parked left arm before it exited.
            # The left arm may leave that pose for its next task before the
            # right actor looks, so the right actor accepts this file.
            (folder/f'left_park_done_{index}').write_text('passed\n')
        if park_overlap:
            return [LogInfo(msg=f'QUEUE PARK COMPLETE: task {index+1}; next actors already planning')]
        return start_after_park(index)
    def after_right(index,event,context):
        if context.is_shutdown:
            return []
        record_stage('right',index,event);persist()
        if event.returncode != 0:
            return fail(f'Right stage failed for task {index+1}')
        task = tasks[index]
        # Construct expected physical locations without prematurely committing
        # inventory success. The verifier must observe the correct object there.
        record = expected[task['object_id']];target = task['target']
        center,surface = cell_center(cfg,2,int(target[3]),int(target[5]),record['spec']['dimensions_m'][2])
        record.update(cell=target,center=center,surface=surface,shelf_link='shelf_2_link',yaw=0.0)
        if early_release and index+1 < len(tasks):
            # The release gate of the next task already ran; book this task here.
            right_done.add(index)
            inventory.succeed(task['id'],session,source_empty=True,target_object_id=task['object_id'])
            inventory.start(tasks[index+1]['id'],session)
            status.update(completed=index+1,current_task=tasks[index+1]['id'],prefetched_task=None)
            persist()
            actions = [LogInfo(msg=f'QUEUE RIGHT COMPLETE: task {index+1}')]
            if index+1 in right_pending:
                right_pending.discard(index+1)
                actions += [LogInfo(msg=f'RIGHT ACTOR START: task {index+2} after the previous right actor'),right_nodes[index+1]]
            return actions
        if overlap and index+1 < len(tasks):
            return start_gate(index+1)
        verify = verify_node(index+1)
        return [measure_start(verify,'verify',index+1),
                RegisterEventHandler(OnProcessExit(target_action=verify,on_exit=lambda e,c,i=index+1:verification_done(i,e,c))),verify]
    def actor_handlers(index):
        handlers = [measure_start(node,stage,index) for node,stage in
                        ((left_nodes[index],'left'),(right_nodes[index],'right'),(park_nodes[index],'park_left'))]
        for node, callback in ((left_nodes[index],after_left),(right_nodes[index],after_right),(park_nodes[index],after_park)):
            handlers.append(RegisterEventHandler(OnProcessExit(target_action=node,on_exit=lambda e,c,i=index,cb=callback:cb(i,e,c))))
        if early_park:
            handlers.append(RegisterEventHandler(OnProcessIO(target_action=left_nodes[index],
                on_stdout=lambda e,i=index:start_park_early(i,e),on_stderr=lambda e,i=index:start_park_early(i,e))))
        return handlers
    for index, task in enumerate(tasks):
        make_actors(index, task)
        actions[0:0] = actor_handlers(index)
    initial = verify_node(0)
    actions.insert(0,measure_start(initial,'verify',0))
    actions.insert(0,RegisterEventHandler(OnProcessExit(target_action=initial,on_exit=lambda e,c:verification_done(0,e,c))))
    def on_shutdown(event,context):
        if status['status'] not in ('failed','succeeded'):
            fail('Interrupted before queue completion')
        return []
    actions.insert(0,RegisterEventHandler(OnShutdown(on_shutdown=on_shutdown)))
    persist();actions.append(initial)
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('state'),DeclareLaunchArgument('report'),
        DeclareLaunchArgument('task_id',default_value=''),
        DeclareLaunchArgument('live',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('overlap',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('pipeline',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('early_table',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('shutdown_on_success',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('reuse_checked_shelf_route',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('faster_shelf_transit',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('reduce_shelf_timing_points',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('faster_free_motion',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('speed_stage1',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('faster_carry',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('carry_stage3',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('carry_stage2',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('carry_scale_10',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('direct_cube',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('direct_cylinder',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('direct_prism',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('paired_direct',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('verify',default_value='full',choices=['full','fast']),
        DeclareLaunchArgument('reduce_table_timing_points',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('coordinated_parking',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('staged_left',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('defer_table_plan',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('occupied_table_probe',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('clear_occupied_table',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('headless',default_value='false',choices=['true','false']),OpaqueFunction(function=setup)])
