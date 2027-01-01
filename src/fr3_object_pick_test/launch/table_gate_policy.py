"""Read-only evidence checks for the sequential left-stage barrier."""
import math


def check_release_manifest(manifest, service):
    if (not service.startswith('/prism_queue/session_') or not service.endswith('/continue_to_table')
            or manifest.get('service') != service or manifest.get('adaptive_gate') is not True
            or not manifest.get('above_pedestal') or manifest.get('clearance_object') or manifest.get('right_held')):
        raise ValueError('Unexpected release gate manifest')


def has_feedback_window(samples, now):
    return (len(samples) >= 3 and samples[-1][0] - samples[0][0] >= .5
            and 0 <= now - samples[-1][0] < 1)


def gate_window_ready(elapsed, start_ns, now_ns, joint_stamps, pose_stamps, ids, samples, now, independent=False):
    """Only newly observed feedback can shorten the fixed wait in fast simulation.

    independent (zone-lock mode): the right arm may keep moving; only its
    feedback must be fresh."""
    if elapsed < 1.0 or start_ns <= 0 or now_ns - start_ns < 600_000_000:
        return False
    for stamps, keys in ((joint_stamps, ('left', 'right')), (pose_stamps, ids)):
        for key in keys:
            stamp = stamps.get(key, -1)
            if stamp <= start_ns or abs(now_ns - stamp) > 200_000_000:
                return False
    complete = True
    for arm in ('left', 'right'):
        if not has_feedback_window(samples[arm], now):
            complete = False
            continue
        if independent and arm == 'right':
            continue
        validate_stationary(samples[arm], now, arm)
    return complete


def validate_gate(manifest, poses, received, right_samples, attached, world_ids, now, *, expected_table_object=None):
    held = manifest['object_id']
    right = manifest.get('right_held')
    # Zone-lock mode: the right arm does not stop for this gate. Its object
    # must only be clear of the shared table, carried or already placed.
    independent = manifest.get('independent') is True
    above = manifest.get('above_pedestal')
    ids = {r['object_id'] for r in manifest['objects']}
    required = [(held, 'left_fr3v2_hand_tcp')]
    # Early release (zone lock): the release gate may also name the previous
    # right object, which must then only be clear of the table.
    if held not in ids or (right is not None and (right == held or right not in ids or (above is not None and not independent))):
        raise ValueError('Invalid gate object identities')
    if right is not None:
        required.append((right,'right_fr3v2_hand_tcp'))
    if sorted(attached) != sorted(required):
        placed = independent and right is not None and sorted(attached) == sorted(required[:1]) and right in world_ids
        if not placed:
            raise ValueError('Unexpected held objects or TCP links')
        required = required[:1]
    carried = {item[0] for item in required}
    if carried & world_ids or not (ids-carried).issubset(world_ids):
        raise ValueError('Idle object obstacles missing or held object duplicated in world')
    for record in manifest['objects']:
        key = record['object_id']
        if key not in poses or not 0 <= now-received.get(key, -1e9) < 1:
            raise ValueError('Object pose stale or missing: '+key)
        position, quaternion = poses[key]
        expected = list(record['center'])
        if key == right and independent:
            clear_y = manifest['table_center'][1]+manifest['table_size'][1]/2+.13
            if not all(math.isfinite(x) for x in position) or position[1] < clear_y:
                raise ValueError('Right object not clear of shared table')
            continue
        if key == right:
            expected = manifest['right_entry']
            if (len(expected)!=3 or not all(math.isfinite(v) for v in expected) or
                    expected[1] < manifest['table_center'][1]+manifest['table_size'][1]/2+.13):
                raise ValueError('Right object not clear of shared table')
        elif key == held and above is not None:
            expected = above
            if len(expected)!=3 or not all(math.isfinite(v) for v in expected):
                raise ValueError('Invalid pedestal waiting point')
        elif key == held:
            stop = manifest.get('pipeline_stop')
            if stop is None:
                expected[1] += .12;expected[2] += .04
            else:
                if (len(stop) != 3 or not all(math.isfinite(v) for v in stop)
                        or stop[1] > manifest['table_center'][1]-manifest['table_size'][1]/2-.13):
                    raise ValueError('Invalid pipeline waiting point')
                expected = stop
        if not all(math.isfinite(x) for x in (*position,*quaternion)) or math.dist(position,expected) >= .003:
            raise ValueError('Object not at verified waiting/resting location: '+key)
        x,y,z,w = quaternion
        if abs(sum(a*a for a in quaternion)-1) > .001 or 1-2*(x*x+y*y) < math.cos(math.radians(.5)):
            raise ValueError('Object not upright: '+key)
        yaw = math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        period = math.pi/2 if record['spec']['shape'] == 'cube' else math.pi
        if key == held and above is not None:
            period = math.pi/2
        if key != expected_table_object and record['spec']['shape'] != 'cylinder' and abs(math.remainder(yaw-record.get('yaw',0.),period)) > .01:
            raise ValueError('Object orientation changed: '+key)
        dims = record['spec']['dimensions_m']
        rotation = ((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),
                    (2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)))
        extent = [sum(abs(rotation[i][j])*dims[j]/2 for j in range(3)) for i in range(2)]
        on_table = all(abs(position[i]-manifest['table_center'][i]) <= manifest['table_size'][i]/2+extent[i]+.03 for i in range(2))
        if key == expected_table_object and not on_table:
            raise ValueError('Expected table object is outside the shared area: '+key)
        if key == held and above is not None and not on_table:
            raise ValueError('Left object not above pedestal')
        if on_table and key != expected_table_object and not (key == held and above is not None):
            raise ValueError('Shared table area is occupied: '+key)
    if not independent:
        validate_stationary(right_samples, now, 'right')


def validate_stationary(samples, now, arm):
    right_samples = samples
    if not has_feedback_window(right_samples, now):
        raise ValueError(f'Fresh stationary {arm}-arm evidence missing')
    for _,q,v in right_samples:
        if len(q)!=7 or len(v)!=7 or not all(math.isfinite(x) for x in (*q,*v)):
            raise ValueError(f'Incomplete {arm}-arm state')
        if any(abs(x)>=.01 for x in v) or any(abs(a-b)>=.001 for a,b in zip(q,right_samples[-1][1])):
            raise ValueError(f'{arm.capitalize()} arm is moving; sequential gate refused')
