"""Read-only evidence checks for the sequential left-stage barrier."""
import math


def validate_gate(manifest, poses, received, right_samples, attached, world_ids, now, *, expected_table_object=None):
    held = manifest['object_id']
    if attached != [(held, 'left_fr3v2_hand_tcp')]:
        raise ValueError('Exactly the selected prism must be attached to the left TCP')
    if held in world_ids or any(r['object_id'] not in world_ids for r in manifest['objects'] if r['object_id'] != held):
        raise ValueError('Idle object obstacles missing or held object duplicated in world')
    for record in manifest['objects']:
        key = record['object_id']
        if key not in poses or not 0 <= now-received.get(key, -1e9) < 1:
            raise ValueError('Object pose stale or missing: '+key)
        position, quaternion = poses[key]
        expected = list(record['center'])
        if key == held:
            expected[1] += .12;expected[2] += .04
        if not all(math.isfinite(x) for x in (*position,*quaternion)) or math.dist(position,expected) >= .003:
            raise ValueError('Object not at verified waiting/resting location: '+key)
        x,y,z,w = quaternion
        if abs(sum(a*a for a in quaternion)-1) > .001 or 1-2*(x*x+y*y) < math.cos(math.radians(.5)):
            raise ValueError('Object not upright: '+key)
        yaw = math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
        period = math.pi/2 if record['spec']['shape'] == 'cube' else math.pi
        if key != expected_table_object and record['spec']['shape'] != 'cylinder' and abs(math.remainder(yaw-record.get('yaw',0.),period)) > .01:
            raise ValueError('Object orientation changed: '+key)
        dims = record['spec']['dimensions_m']
        rotation = ((1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)),
                    (2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)))
        extent = [sum(abs(rotation[i][j])*dims[j]/2 for j in range(3)) for i in range(2)]
        on_table = all(abs(position[i]-manifest['table_center'][i]) <= manifest['table_size'][i]/2+extent[i]+.03 for i in range(2))
        if key == expected_table_object and not on_table:
            raise ValueError('Expected table object is outside the shared area: '+key)
        if on_table and key != expected_table_object:
            raise ValueError('Shared table area is occupied: '+key)
    validate_stationary(right_samples, now, 'right')


def validate_stationary(samples, now, arm):
    right_samples = samples
    if len(right_samples) < 3 or right_samples[-1][0]-right_samples[0][0] < .5 or not 0 <= now-right_samples[-1][0] < 1:
        raise ValueError(f'Fresh stationary {arm}-arm evidence missing')
    for _,q,v in right_samples:
        if len(q)!=7 or len(v)!=7 or not all(math.isfinite(x) for x in (*q,*v)):
            raise ValueError(f'Incomplete {arm}-arm state')
        if any(abs(x)>=.01 for x in v) or any(abs(a-b)>=.001 for a,b in zip(q,right_samples[-1][1])):
            raise ValueError(f'{arm.capitalize()} arm is moving; sequential gate refused')
