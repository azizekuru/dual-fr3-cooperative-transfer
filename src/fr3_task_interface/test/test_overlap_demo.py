import json
from pathlib import Path
import runpy
import tempfile
import unittest


demo = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts' / 'overlap_demo.py'))


class OverlapDemoTest(unittest.TestCase):
    def test_mixed_carry_keeps_default_profile_unchanged(self):
        self.assertIn('--carry-stage3', demo['combined_options']({'FR3_MIXED_CARRY': '1'})[1])
        self.assertIn('--carry-scale-10', demo['combined_options']({})[1])

    def test_combined_profile_is_scoped_to_child(self):
        original = {'PATH': '/bin', 'FR3_PROFILE_ENTRY': '0'}
        child, options = demo['combined_options'](original)
        self.assertEqual(original, {'PATH': '/bin', 'FR3_PROFILE_ENTRY': '0'})
        self.assertEqual(child['PATH'], '/bin')
        self.assertNotIn('GALLIUM_DRIVER', child)
        self.assertEqual(child['FR3_PROFILE_ENTRY'], '1')
        self.assertEqual(child['FR3_PROFILE_ALIGN'], '3')
        self.assertEqual(child['FR3_PROFILE_PREVIEW_ENTRY'], '0')
        self.assertEqual(child['FR3_LEFT_OBJECT_TIMING'], '1')
        self.assertEqual(child['FR3_OBJECT_TIMING'], '1')
        self.assertIn('--carry-scale-10', options)
        self.assertIn('--paired-direct', options)
        self.assertEqual(options[options.index('--verify') + 1], 'fast')

    def test_lower_pair_recreates_obstacles_without_completed_tasks(self):
        full = demo['prepare'](all_eight=True)
        pair = demo['prepare'](lower_pair=True)
        self.assertEqual(pair['objects'], full['objects'])
        self.assertEqual([t['source'] for t in pair['tasks']], ['s1r4c1','s1r4c2'])
        for i, task in enumerate(full['tasks']):
            src, dst = task['source'], task['target']
            if i < 4:
                src, dst = dst, src
            self.assertEqual(pair['cells'][src]['object_id'], task['object_id'])
            self.assertEqual(pair['cells'][dst]['state'], 'empty')

    def test_all_eight_reuses_full_scene(self):
        full = demo['prepare'](full_rack=True)
        all_tasks = demo['prepare'](all_eight=True)
        self.assertEqual(all_tasks['objects'], full['objects'])
        self.assertEqual(len(all_tasks['tasks']), 8)
        self.assertEqual([t['source'] for t in all_tasks['tasks'][:3]], [t['source'] for t in full['tasks']])
        self.assertEqual({t['object_id'] for t in all_tasks['tasks']}, set(full['objects']))
        for task in all_tasks['tasks']:
            self.assertEqual(task['target'], 's2' + task['source'][2:])

    def test_full_rack_keeps_five_neighbors(self):
        full = demo['prepare'](full_rack=True)
        sparse = demo['prepare'](mixed=True)
        self.assertEqual(len(full['objects']), 8)
        self.assertEqual(len(full['tasks']), 3)
        for a,b in zip(full['tasks'],sparse['tasks']):
            for key in ('source','target','object_id'):
                self.assertEqual(a[key],b[key])
        selected = {task['source'] for task in full['tasks']}
        idle = [c['object_id'] for k,c in full['cells'].items() if k.startswith('s1') and k not in selected]
        self.assertEqual(len(set(idle)),5)
        self.assertTrue(all(name in full['objects'] for name in idle))
        self.assertTrue(all(c['state']=='empty' for k,c in full['cells'].items() if k.startswith('s2')))

    def test_neighbor_support_does_not_mask_transient_contact_or_motion(self):
        sample = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts' / 'idle_watch.py'))['IdleSample']
        item = sample('s1r1c1','box')
        own = 'box::link::col'
        board = 'fr3_duo_gazebo::shelf_1_link::shelf_1_prototype_3_collision_collision_3'
        item.pose((0,0,1),0,False)
        item.contact(board,own,0,True)
        self.assertTrue(item.fresh(.1))
        self.assertIsNone(item.unexpected)
        item.contact(own,'left_fr3v2_hand',.1,True)
        item.contact(own,board,.2,True)
        item.pose((.005,0,1),.2,True)
        item.pose((0,0,1),.3,True)
        self.assertEqual(item.drift_mm,5.)
        self.assertIsNotNone(item.unexpected)
        self.assertFalse(item.fresh(2))
        item.pose((0,0,1),2,True)
        self.assertGreater(item.gap_s,1)

    def test_mixed_cells_and_shapes(self):
        state = demo['prepare'](mixed=True)
        self.assertEqual([t['target'] for t in state['tasks']], ['s2r3c1','s2r3c2','s2r2c1'])
        specs = [state['objects'][t['object_id']] for t in state['tasks']]
        self.assertEqual([s['shape'] for s in specs], ['cuboid','cylinder','cube'])
        self.assertEqual([s['dimensions_m'][2] for s in specs], [.035,.06,.04])
        for task in state['tasks']:
            self.assertEqual(state['cells'][task['source']]['object_id'], task['object_id'])
            self.assertEqual(state['cells'][task['target']]['state'], 'empty')

    def test_mixed_report_rejects_all_prisms(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            report = run / 'report.json'
            report.write_text(json.dumps(dict(task_count=3, tasks=[dict(object_profile='prism60')]*3)))
            with self.assertRaisesRegex(ValueError, 'Karma'):
                demo['check'](run,report,mixed=True)

    def test_pipeline_needs_six_segments_per_transition(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            report = run / 'report.json'
            report.write_text(json.dumps(dict(mode='paired_pickups', pipeline=True, task_count=3,
                                              status='succeeded', completed=3, elapsed_s=15)))
            lines = []
            for pair in range(2):
                lines.append(f'PAIRED PICKUP: left task {pair+2}, right task {pair+1}')
                for segment in range(6*pair, 6*pair+6):
                    lines.append(f'PAIRED PASSED: segment={segment} overlap_samples=8')
            log = run / 'run.log'
            log.write_text('\n'.join(lines))
            demo['check'](run, report, pipeline=True)
            with self.assertRaises(ValueError):
                demo['check'](run, report)
            log.write_text('\n'.join(lines[:-2]))
            with self.assertRaises(ValueError):
                demo['check'](run, report, pipeline=True)

    def test_isolated_prisms(self):
        state = demo['prepare']()
        self.assertEqual(len(state['objects']), 3)
        self.assertEqual([task['source'] for task in state['tasks']], ['s1r3c1', 's1r3c2', 's1r2c1'])
        for task in state['tasks']:
            self.assertEqual(state['cells'][task['source']]['object_id'], task['object_id'])
            self.assertEqual(state['cells'][task['target']]['state'], 'empty')

    def test_both_transitions_required(self):
        with tempfile.TemporaryDirectory() as folder:
            run = Path(folder)
            report = run / 'report.json'
            report.write_text(json.dumps(dict(mode='paired_pickups', task_count=3,
                                              status='succeeded', completed=3, elapsed_s=12)))
            lines = []
            for pair in range(2):
                lines.append(f'PAIRED PICKUP: left task {pair+2}, right task {pair+1}')
                for segment in range(4*pair, 4*pair+4):
                    lines.append(f'PAIRED PASSED: segment={segment} overlap_samples=10')
            log = run / 'run.log'
            log.write_text('\n'.join(lines))
            demo['check'](run, report)
            for invalid in (lines[:5], lines[:-1], lines + lines[-1:],
                            [line.replace('segment=7 overlap_samples=10', 'segment=7 overlap_samples=0')
                             for line in lines]):
                log.write_text('\n'.join(invalid))
                with self.assertRaises(ValueError):
                    demo['check'](run, report)
