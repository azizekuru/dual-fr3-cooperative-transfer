#!/usr/bin/env python3
"""Verify every object's physical position before updating the shared scene.

No arm commands. Keeps idle objects as obstacles and preserves the existing ACM.
"""
import argparse
import copy
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import CollisionObject, AllowedCollisionEntry, PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive


def main():
    parser = argparse.ArgumentParser();parser.add_argument('--manifest', required=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Node('queue_scene_verify', automatically_declare_parameters_from_overrides=True)
    rc = 1
    try:
        records = json.loads(Path(args.manifest).read_text())['objects']
        latest, stable, stamps, received = {}, {}, {}, {}
        def observe(object_id, message):
            stamp = message.header.stamp.sec*1000000000+message.header.stamp.nanosec
            if stamp <= stamps.get(object_id, -1):
                return
            p = copy.deepcopy(message.pose);p.position.z -= .05
            old = latest.get(object_id)
            distance = math.inf if old is None else math.dist(
                (p.position.x,p.position.y,p.position.z), (old.position.x,old.position.y,old.position.z))
            stable[object_id] = stable.get(object_id, 0)+1 if distance < .0005 else 0
            stamps[object_id] = stamp;received[object_id] = time.monotonic();latest[object_id] = p
        subscriptions = [node.create_subscription(PoseStamped, r['pose_topic'],
            lambda msg, object_id=r['object_id']: observe(object_id,msg), qos_profile_sensor_data) for r in records]
        deadline = time.monotonic()+90
        def spin_until(predicate):
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
                if predicate():
                    return
            raise RuntimeError('Queue scene verification timeout')
        spin_until(lambda: all(stable.get(r['object_id'],0)>=3 and
            time.monotonic()-received[r['object_id']]<1 for r in records))
        for record in records:
            p = latest[record['object_id']]
            if math.dist((p.position.x,p.position.y,p.position.z),record['center']) >= .003:
                raise RuntimeError(f"Physical object not at expected cell: {record['object_id']} {record['cell']}")
            q = p.orientation
            if 1-2*(q.x*q.x+q.y*q.y) < math.cos(math.radians(.5)):
                raise RuntimeError(f"Idle object not upright: {record['object_id']}")
            shape = record['spec']['shape']
            if shape != 'cylinder':
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                period = math.pi/2 if shape == 'cube' else math.pi
                if abs(math.remainder(yaw-record.get('yaw',0.),period)) > .01:
                    raise RuntimeError(f"Object orientation changed unexpectedly: {record['object_id']}")
        get = node.create_client(GetPlanningScene, '/get_planning_scene')
        apply = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        spin_until(lambda: get.service_is_ready() and apply.service_is_ready())
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        future = get.call_async(request);spin_until(future.done)
        current = future.result().scene
        if current.robot_state.attached_collision_objects:
            raise RuntimeError('Cannot reconcile while any object remains attached')
        acm = current.allowed_collision_matrix
        for name in [r['object_id'] for r in records]+[r['shelf_link'] for r in records]:
            if name not in acm.entry_names:
                for row in acm.entry_values:
                    row.enabled.append(False)
                acm.entry_names.append(name)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
        objects = []
        for record in records:
            index = acm.entry_names.index(record['object_id'])
            # Only the validated resting object's supporting rack is exempted;
            # its collisions with arm links and other objects remain enabled.
            for shelf in ('shelf_1_link','shelf_2_link','table_link'):
                if shelf in acm.entry_names:
                    other = acm.entry_names.index(shelf)
                    allow = shelf == record['shelf_link']
                    acm.entry_values[index].enabled[other] = allow
                    acm.entry_values[other].enabled[index] = allow
            obj = CollisionObject();obj.id = record['object_id'];obj.header.frame_id = 'world';obj.operation = CollisionObject.ADD
            shape = SolidPrimitive();dims = record['spec']['dimensions_m']
            if record['spec']['shape'] == 'cylinder':
                shape.type = SolidPrimitive.CYLINDER;shape.dimensions = [dims[2],dims[0]/2]
            else:
                shape.type = SolidPrimitive.BOX;shape.dimensions = dims
            obj.primitives = [shape];obj.primitive_poses = [latest[obj.id]];objects.append(obj)
        request = ApplyPlanningScene.Request();request.scene.is_diff = True;request.scene.robot_state.is_diff = True
        request.scene.allowed_collision_matrix = acm;request.scene.world.collision_objects = objects
        future = apply.call_async(request);spin_until(future.done)
        if not future.result().success:
            raise RuntimeError('Shared planning scene update rejected')
        node.get_logger().info(f'QUEUE SCENE VERIFIED: {len(records)} distinct physical objects; all idle obstacles retained')
        rc = 0
    except Exception as error:
        node.get_logger().error(f'QUEUE SCENE VERIFY FAILED: {error}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return rc


if __name__ == '__main__':
    raise SystemExit(main())
