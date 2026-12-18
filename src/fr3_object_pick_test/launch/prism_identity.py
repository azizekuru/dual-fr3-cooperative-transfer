"""Per-object names, with legacy defaults preserved for the baseline."""
import re


def object_binding(object_id='target_box'):
    if (not isinstance(object_id, str) or
            not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]{0,63}', object_id) or
            object_id == 'fr3_duo_gazebo'):
        raise ValueError('Invalid or reserved object_id')
    return {
        'object_id': object_id,
        'object_pose_topic': '/target_box/pose' if object_id == 'target_box' else f'/objects/{object_id}/pose',
        'object_contact_topic': '/placement/box_contacts' if object_id == 'target_box' else f'/objects/{object_id}/contacts',
        'gazebo_pose_topic': f'/model/{object_id}/pose',
        'gazebo_contact_topic': f'/world/empty/model/{object_id}/link/link/sensor/box_contacts/contact',
    }
