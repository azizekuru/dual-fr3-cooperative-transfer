"""Object-frame geometric grasp candidates, not robot targets or validated grasps."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from .inventory import Inventory
from .objects import geometry, validate_object
from .physics import properties


def candidates(spec, operational_gap_m=0.08, clearance_per_side_m=0.002):
    validate_object(spec)
    if (not math.isfinite(operational_gap_m) or operational_gap_m <= 0 or
            not math.isfinite(clearance_per_side_m) or clearance_per_side_m < 0):
        raise ValueError('Açıklık pozitif, yaklaşma payı negatif olmayan sonlu sayı olmalı.')
    result = []
    for closing_axis, approach_axis in ((0, 1), (1, 0)):
        width = spec['dimensions_m'][closing_axis]
        gap = width + 2 * clearance_per_side_m
        contacts = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        contacts[0][closing_axis] = -width / 2
        contacts[1][closing_axis] = width / 2
        for sign in (-1, 1):
            approach = [0, 0, 0];approach[approach_axis] = sign
            result.append({
                'id': f"close_{'xy'[closing_axis]}_approach_{'plus' if sign > 0 else 'minus'}_{'xy'[approach_axis]}",
                'frame': 'object_local', 'object_orientation': 'upright_z',
                'closing_axis': 'xy'[closing_axis], 'approach_direction': approach,
                'contact_points_m': [list(p) for p in contacts], 'contact_center_m': [0, 0, 0],
                'nominal_object_width_m': width,
                'pregrasp_gap_m': gap, 'nominal_pregrasp_per_finger_m': gap / 2,
                'nominal_contact_per_finger_m': width / 2,
                'width_check': 'pass' if gap <= operational_gap_m + 1e-12 else 'reject',
                'rejection_reason': None if gap <= operational_gap_m + 1e-12 else 'opening_exceeds_operational_limit',
                'contact_surface': 'curved' if spec['shape'] == 'cylinder' else 'planar',
                'status': 'not_validated', 'closing_command': None, 'execution_enabled': False,
                'required_validation': ['object_to_world_transform', 'hand_tcp_mapping',
                                        'ik_and_joint_limits', 'approach_and_shelf_collision',
                                        'finger_contacts_and_force', 'lift_and_hold',
                                        'carry_rotation_and_slip', 'placement'],
            })
    return result


def build_report(inventory):
    inventory.validate()
    if inventory.data['needs_reconciliation'] or any(
            c['state'] == 'unknown' for c in inventory.data['cells'].values()):
        raise ValueError('Belirsiz konumlar için önce raf planı doğrulanmalı.')
    objects = []
    for cell, location in inventory.data['cells'].items():
        if location['state'] != 'occupied':
            continue
        obj = location['object_id'];spec = inventory.data['objects'][obj]
        objects.append({'object_id': obj, 'cell': cell, 'definition': spec,
                        'geometry': geometry(spec),
                        'candidate_physics': {**properties(spec), 'status': 'assumed_homogeneous_body'},
                        'grasp_candidates': candidates(spec)})
    return {
        'format': 'fr3_grasp_candidates', 'version': 1,
        'inventory_revision': inventory.data['revision'], 'execution_enabled': False,
        'scope': 'geometric width screening only; no IK, contact, grasp or transfer validation',
        'gripper_assumptions': {
            'command_units': 'metres per finger', 'nominal_gap_relation': 'gap = 2 * finger_position',
            'operational_open_per_finger_m': 0.04, 'operational_gap_m': 0.08,
            'source': 'fr3_cooperative_control/src/tasks/{left,right}_transfer.cpp: command(0.04, false)',
            'hardware_maximum_claimed': False, 'clearance_per_side_m': 0.002,
        },
        'objects': objects,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description='Doğrulanmamış nesne kavrama adayları; robot çalışmaz.')
    parser.add_argument('--state', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True, help='yeni JSON raporu')
    args = parser.parse_args(argv)
    try:
        raw = args.state.expanduser().read_bytes()
        report = build_report(Inventory(json.loads(raw)))
        report['input_sha256'] = hashlib.sha256(raw).hexdigest()
        destination = args.out.expanduser().resolve()
        if destination.suffix.lower() != '.json':
            raise ValueError('Çıktı dosyası .json ile bitmeli.')
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, ensure_ascii=False, indent=2)
        for item in report['objects']:
            accepted = [c for c in item['grasp_candidates'] if c['width_check'] == 'pass']
            widths = sorted({round(c['pregrasp_gap_m'] * 1000, 3) for c in accepted})
            print(f"{item['cell']} {item['definition']['label']}: {len(accepted)} açıklık adayı, "
                  f"parmaklar arası hazırlık açıklıkları {widths} mm")
        print(f'Rapor: {destination}')
        print('Bunlar geometrik adaylardır; robot çalıştırılmadı ve kavrama doğrulanmadı.')
        return 0
    except (OSError, ValueError) as error:
        print(f'Kavrama raporu hazırlanamadı: {error}')
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
