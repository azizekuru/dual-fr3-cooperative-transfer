#!/usr/bin/env python3
"""Coordinator for a sequential experiment: no robot trajectory commands."""
import argparse
import json
import sys
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
from std_srvs.srv import Trigger
sys.path.insert(0, str(Path(get_package_share_directory('fr3_object_pick_test'))/'launch'))
from table_gate_policy import validate_gate, validate_stationary, gate_window_ready, has_feedback_window, check_release_manifest


class SimBudget:
    """Time budget for a wait paced by the simulation (twin of prism_test::SimDeadline).

    On a slow machine a fixed wall-clock limit expires while the simulation is
    still progressing normally. This budget expires only after budget_s of BOTH
    wall and simulation time, or when the simulation clock has not advanced for
    stall_s wall seconds (frozen or crashed simulator).
    """
    def __init__(self,node,budget_s=600.0,stall_s=120.0):
        self.node=node;self.budget_s=budget_s;self.stall_s=stall_s
        self.wall_start=time.monotonic();self.advanced=self.wall_start
        self.sim_start=None;self.sim_last=None

    def expired(self):
        now=time.monotonic();sim_now=self.node.get_clock().now().nanoseconds*1e-9
        if sim_now>0:
            if self.sim_start is None:self.sim_start=sim_now
            if self.sim_last is None or sim_now>self.sim_last:
                self.sim_last=sim_now;self.advanced=now
        if now-self.advanced>self.stall_s:
            return 'simulation clock stalled'
        sim_elapsed=0.0 if self.sim_start is None else self.sim_last-self.sim_start
        if now-self.wall_start>self.budget_s and sim_elapsed>self.budget_s:
            return 'wall and simulation time budget exceeded'
        return ''


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--manifest',required=True)
    parser.add_argument('--await-service')
    args,ros_args=parser.parse_known_args();rclpy.init(args=ros_args)
    node=Node('left_table_gate',automatically_declare_parameters_from_overrides=True)
    code=1
    try:
        path=Path(args.manifest)
        if args.await_service:
            gate=node.create_client(Trigger,args.await_service)
            scene=node.create_client(GetPlanningScene,'/get_planning_scene')
            # Waits for the right arm, which is paced by the simulation.
            exit_budget=SimBudget(node)
            while not path.is_file():
                reason=exit_budget.expired()
                if not rclpy.ok() or reason:
                    raise RuntimeError('No successful right exit for release gate'+(f' ({reason})' if reason else ''))
                rclpy.spin_once(node,timeout_sec=.05)
        manifest=json.loads(path.read_text())
        if args.await_service:
            check_release_manifest(manifest,args.await_service)
            node.get_logger().info('PREWARMED RELEASE GATE: right exit confirmed, starting fresh observations')
        check_both=any(manifest.get(k) for k in ('clearance_object','right_held','above_pedestal'))
        if not manifest['service'].startswith('/prism_queue/session_'):
            raise ValueError('Session-scoped gate service required')
        poses,received,stamps={},{},{}
        joint_samples={'left':[],'right':[]}
        joint_stamp={'left':-1,'right':-1}
        def pose(key,msg):
            stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            if stamp <= stamps.get(key,-1):return
            stamps[key]=stamp;p=msg.pose.position;q=msg.pose.orientation
            poses[key]=([p.x,p.y,p.z-.05],[q.x,q.y,q.z,q.w]);received[key]=time.monotonic()
        def joints(msg, arm):
            stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            if stamp<=joint_stamp[arm]:return
            names=[f'{arm}_fr3v2_joint{i+1}' for i in range(7)]
            if any(name not in msg.name for name in names):return
            indices=[msg.name.index(name) for name in names]
            if any(i>=len(msg.position) or i>=len(msg.velocity) for i in indices):return
            joint_stamp[arm]=stamp;now=time.monotonic()
            samples=joint_samples[arm]
            samples.append((now,[msg.position[i] for i in indices],[msg.velocity[i] for i in indices]))
            while samples and now-samples[0][0]>1:samples.pop(0)
        subscriptions=[node.create_subscription(PoseStamped,r['pose_topic'],lambda m,k=r['object_id']:pose(k,m),qos_profile_sensor_data) for r in manifest['objects']]
        def observe_joints(msg):
            joints(msg,'right')
            if check_both:
                joints(msg,'left')
        subscriptions.append(node.create_subscription(JointState,'/joint_states',observe_joints,qos_profile_sensor_data))
        if not args.await_service:
            gate=node.create_client(Trigger,manifest['service']);scene=node.create_client(GetPlanningScene,'/get_planning_scene')
        # The left stage is paced by the simulation. On a slow machine 600 wall
        # seconds can pass before the left actor even reaches its gate, so time
        # out only after 600 s of BOTH wall and simulation time. A stalled
        # simulation clock still ends the wait.
        budget=SimBudget(node);wall_deadline=None
        def wait(predicate):
            while rclpy.ok():
                rclpy.spin_once(node,timeout_sec=.05)
                if predicate():return
                reason=budget.expired()
                if reason:
                    raise RuntimeError(f'Left-stage coordinator timeout: {reason}')
                if wall_deadline is not None and time.monotonic()>wall_deadline:
                    raise RuntimeError('Left-stage coordinator timeout')
            raise RuntimeError('Left-stage coordinator timeout')
        wait(lambda:gate.service_is_ready() and scene.service_is_ready())
        if manifest.get('independent') is True and manifest.get('right_held'):
            # Zone-lock mode: the right arm does not pause for this gate. Wait
            # (do not fail) until its object has left the shared table.
            right_id=manifest['right_held']
            clear_y=manifest['table_center'][1]+manifest['table_size'][1]/2+.13
            def right_clear():
                p=poses.get(right_id)
                return p is not None and 0<=time.monotonic()-received.get(right_id,-1e9)<1 and p[0][1]>=clear_y
            node.get_logger().info('ZONE LOCK GATE: waiting until the right object is clear of the shared table')
            wait(right_clear)
            node.get_logger().info('ZONE LOCK GATE: right object clear of the shared table')
        node.get_logger().info('LEFT TABLE GATE HOLD CHECK: checking object poses and joint feedback')
        start=time.monotonic()
        adaptive = (manifest.get('adaptive_gate') is True and not manifest.get('clearance_object')
                    and bool(manifest.get('right_held') or manifest.get('above_pedestal')))
        if adaptive:
            # Do not credit samples collected before the left actor reached its gate.
            for history in joint_samples.values():
                history.clear()
            start_ns=node.get_clock().now().nanoseconds
            ids=[r['object_id'] for r in manifest['objects']]
            def window_ready():
                nonlocal start_ns
                now=time.monotonic()
                sim=node.get_clock().now().nanoseconds
                if start_ns <= 0:
                    start_ns=sim
                if now-start > 18:
                    evidence = ', '.join(
                        f'{arm}: count={len(rows)} span={rows[-1][0]-rows[0][0]:.3f}s age={now-rows[-1][0]:.3f}s'
                        if rows else f'{arm}: no samples' for arm, rows in joint_samples.items())
                    raise RuntimeError('Adaptive table gate missing fresh simulation feedback — ' + evidence)
                return gate_window_ready(now-start,start_ns,sim,joint_stamp,stamps,ids,joint_samples,now,
                                         independent=manifest.get('independent') is True)
            wait(window_ready)
            node.get_logger().info(f'ADAPTIVE GATE WINDOW: wall={time.monotonic()-start:.3f} s')
        else:
            wait(lambda:time.monotonic()-start>=3)
        # Discovery and joint feedback may arrive later than the pose topics.
        # Require a complete stationary window before querying the scene.
        wall_deadline=time.monotonic()+15
        def feedback_ready():
            now=time.monotonic()
            for arm in ('right','left') if check_both else ('right',):
                if arm=='right' and manifest.get('independent') is True:
                    continue  # zone-lock mode: the right arm keeps moving
                samples=joint_samples[arm]
                if not has_feedback_window(samples,now):
                    return False
                validate_stationary(samples,now,arm)
            return True
        wait(feedback_ready)
        request=GetPlanningScene.Request()
        request.components.components=PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS | PlanningSceneComponents.WORLD_OBJECT_NAMES
        future=scene.call_async(request);wait(future.done);snapshot=future.result().scene
        attached=[(o.object.id,o.link_name) for o in snapshot.robot_state.attached_collision_objects]
        world_ids={o.id for o in snapshot.world.collision_objects}
        clearance_object=manifest.get('clearance_object')
        now=time.monotonic()
        validate_gate(manifest,poses,received,joint_samples['right'],attached,world_ids,now,
                      expected_table_object=clearance_object)
        if check_both:
            validate_stationary(joint_samples['left'],now,'left')
        if adaptive and not window_ready():
            raise RuntimeError('Adaptive table gate feedback stale after scene query')
        if clearance_object:
            node.get_logger().info('LEFT HOLD VERIFIED FOR TABLE CLEARANCE')
            code=0
            return code
        future=gate.call_async(Trigger.Request());wait(future.done)
        if not future.result().success:raise RuntimeError('Left actor rejected table permit: '+future.result().message)
        node.get_logger().info('LEFT TABLE GATE PASSED: verified poses and attachments; one-shot continuation granted')
        code=0
    except Exception as error:
        node.get_logger().error('LEFT TABLE GATE FAILED: '+str(error))
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return code


if __name__=='__main__':raise SystemExit(main())
