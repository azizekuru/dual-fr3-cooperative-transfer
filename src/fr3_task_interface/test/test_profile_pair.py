import csv
import json
from pathlib import Path
import runpy
import tempfile
import unittest


profile = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts' / 'profile_pair.py'))


class ProfilePairTest(unittest.TestCase):
    def test_trio_checks_both_transitions_and_actual_overlap(self):
        routes = profile['pair_routes'](trio=True)
        self.assertEqual([r[0] for r in routes], ['prism', 'cylinder', 'cube'])
        self.assertEqual(len(set(r[1] for r in routes)), 3)
        self.assertEqual(len(set(r[2] for r in routes)), 3)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded', trio=True)))
            (folder / 'events.csv').write_text('monotonic_s,event\n')
            log = ''
            for i, shape in enumerate(('PRISM', 'CYLINDER')):
                log += f'PAIRED PICKUP: left task {i+2}, right task {i+1}\n'
                log += f'[queue_right_{i}]: DIRECT {shape} IK EXECUTED\n'
                for j in range(8):
                    log += f'PAIRED PASSED: segment={8*i+j} overlap_samples=10\n'
            log += '[queue_right_2]: DIRECT CUBE IK EXECUTED\n'
            def check(content):
                (folder / 'run.log').write_text(content)
                return profile['summarize'](folder)
            result = check(log)
            self.assertTrue(result['transitions_verified'])
            for shape, _, _ in routes:
                self.assertEqual(result['event_counts'][f'direct_{shape}_executed'], 1)
            self.assertFalse(check(log.replace('segment=15', 'segment=14'))['transitions_verified'])
            self.assertFalse(check(log.replace('overlap_samples=10', 'overlap_samples=0'))['transitions_verified'])
            self.assertFalse(check(log.replace('left task 3', 'left task 2'))['transitions_verified'])

    def test_prism_first_preserves_shape_in_report(self):
        self.assertEqual(profile['pair_routes'](prism_first=True), (
            ('prism', 's1r3c1', 's2r4c2'), ('cylinder', 's1r3c2', 's2r4c1')))
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded',
                prism_first=True, direct_prism=True, paired_direct=True)))
            (folder / 'events.csv').write_text(
                'monotonic_s,event\n1,[queue_right_0]: RIGHT SHELF LEG TIMING: '
                'planning_wall=0.2 s execution_wall=3 s trajectory_sim=2.3 s\n')
            for marker in ('FALLBACK', 'EXECUTED'):
                (folder / 'run.log').write_text('[queue_right_0]: DIRECT PRISM IK ' + marker)
                result = profile['summarize'](folder)
                self.assertEqual(result['stage_totals_s']['prism_leg_sim'], 2.3)
                self.assertEqual(result['event_counts']['direct_prism_' + marker.lower()], 1)
                self.assertNotIn('cube_leg_sim', result['event_counts'])

    def test_paired_direct_records_first_shape_and_last_shape_separately(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded',
                cylinder_last=True, direct_cylinder=True, direct_cube=True, paired_direct=True)))
            (folder / 'events.csv').write_text('monotonic_s,event\n')
            (folder / 'run.log').write_text(
                '[queue_right_0]: DIRECT CUBE IK EXECUTED\n'
                '[queue_right_1]: DIRECT CYLINDER IK FALLBACK\n')
            counts = profile['summarize'](folder)['event_counts']
            self.assertEqual(counts['direct_cube_executed'], 1)
            self.assertEqual(counts['direct_cylinder_fallback'], 1)
            self.assertNotIn('direct_cylinder_executed', counts)

    def test_cylinder_last_preserves_cells_and_tracks_the_independent_arm(self):
        routes = profile['pair_routes']
        self.assertEqual(routes(True), routes()[::-1])
        self.assertEqual(routes(True)[1], ('cylinder', 's1r3c2', 's2r4c1'))
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded',
                cylinder_last=True, direct_cylinder=True, direct_cube=True)))
            timing = 'RIGHT SHELF LEG TIMING: planning_wall=0.2 s execution_wall=3 s trajectory_sim='
            with (folder / 'events.csv').open('w', newline='') as stream:
                csv.writer(stream).writerows([('monotonic_s', 'event'),
                    (1, '[queue_right_0]: ' + timing + '2.1 s'),
                    (5, '[queue_right_1]: ' + timing + '3.5 s')])
            for marker in ('EXECUTED', 'FALLBACK', 'QUALIFIED'):
                (folder / 'run.log').write_text(
                    '[queue_right_0]: DIRECT CYLINDER IK EXECUTED\n'
                    '[queue_right_1]: DIRECT CYLINDER IK ' + marker)
                result = profile['summarize'](folder)
                self.assertEqual(result['stage_totals_s']['cylinder_leg_sim'], 3.5)
                self.assertEqual(result['stage_totals_s']['cube_leg_sim'], 2.1)
                counts = result['event_counts']
                self.assertEqual(counts['direct_cylinder_' + marker.lower()], 1)
                self.assertEqual(counts.get('direct_cylinder_executed', 0), int(marker == 'EXECUTED'))

    def test_direct_cube_execution_is_distinct_from_fallback(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / 'profile.json').write_text(json.dumps(
                dict(process_s=10, wall_s=10, measured_s=0, result='succeeded', direct_cube=True)))
            timing = 'RIGHT SHELF LEG TIMING: planning_wall=0.2 s execution_wall=3 s trajectory_sim=2.1 s'
            with (folder / 'events.csv').open('w', newline='') as stream:
                csv.writer(stream).writerows([('monotonic_s', 'event'),
                                               (1, '[queue_right_0]: ' + timing),
                                               (5, '[queue_right_1]: ' + timing)])
            for marker in ('EXECUTED', 'FALLBACK', 'QUALIFIED'):
                (folder / 'run.log').write_text('[queue_right_1]: DIRECT CUBE IK ' + marker)
                result = profile['summarize'](folder)
                self.assertEqual(result['stage_totals_s']['cube_leg_sim'], 2.1)
                self.assertEqual(result['event_counts'].get('direct_cube_executed', 0),
                                 int(marker == 'EXECUTED'))
                self.assertEqual(result['event_counts']['direct_cube_' + marker.lower()], 1)

    def test_motion_partition(self):
        samples = profile['Samples']()
        samples.active = True
        for i, (left, right) in enumerate([(0, 0), (0, 0), (1, 0), (1, 1), (2, 2)]):
            samples.clock = i * .05
            samples.joints(i * .1, [[left], [right]])
        stats = samples.summary()
        for key in ('idle_s', 'left_only_s', 'right_only_s', 'both_s'):
            self.assertAlmostEqual(stats[key], .1)
        self.assertAlmostEqual(stats['rtf'], .5)

    def test_gap_and_reset_excluded(self):
        samples = profile['Samples']()
        samples.active = True
        for now, clock in [(0, 2), (1, 3), (1.1, 0)]:
            samples.clock = clock
            samples.joints(now, [[0], [0]])
        self.assertAlmostEqual(samples.summary()['missing_s'], 1.1)
        self.assertIsNone(samples.summary()['rtf'])

    def test_distinct_arms_and_clock_disagreement(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            stats = dict(process_s=120, wall_s=110, measured_s=0, result='failed')
            (folder / 'profile.json').write_text(json.dumps(stats))
            with (folder / 'events.csv').open('w', newline='') as stream:
                csv.writer(stream).writerows([
                    ('monotonic_s', 'event', 'sim_s'),
                    (0, 'QUEUE SCENE VERIFIED:', .5),
                    (0, 'PAIRED START: segment=1 duration=38.683 sim s'),
                    (0, '[queue_right_0]: PRISM OBJECT BINDING:'),
                    (1, '[queue_right_0]: RIGHT PRISM PREFLIGHT PASSED:'),
                    (1, '[queue_left_1]: LEFT SOURCE READY:'),
                    (2, '[queue_left_0]: LEFT TABLE PERMIT ACCEPTED:'),
                    (5, '[queue_left_1]: LEFT TABLE PERMIT ACCEPTED:'),
                    (6, 'RIGHT SHELF LEG TIMING: planning_wall=0.2 s execution_wall=3 s trajectory_sim=2.1 s'),
                    (7, 'QUEUE SCENE VERIFIED:', 5),
                ])
            (folder / 'run.log').write_text(
                '[queue_left_1]: PRISM TIMING FALLBACK: TOTG retries exhausted (entry)\n'
                '[queue_left_1]: ENTRY TIMING TEST: simulating timing failure\n'
                '[queue_left_1]: ENTRY TIMING RECOVERED: stride=8 duration=5.5 sim s\n'
                '[queue_right_0]: ENTRY TIMING REJECTED: invalid\n'
                '[queue_right_0]: PRISM TIMING FALLBACK: TOTG success=0 duration=0.000 s park_lift=0\n'
                '[queue_right_1]: PRISM TIMING FALLBACK: TOTG success=0 duration=0.000 s park_lift=0\n'
                'RIGHT SHELF ROUTE RECHECK: wall=1.234 s\n'
                'RIGHT SHELF ROUTE RECHECK: wall=2.000 s\n'
                'RIGHT SHELF REDUCED TIMING PASSED: raw=800 input=101\n'
                'LEFT TABLE REDUCED TIMING PASSED: raw=800 input=101\n'
                'RIGHT SHELF REDUCED TIMING FALLBACK: test\n')
            result = profile['summarize'](folder)
            self.assertAlmostEqual(result['stage_totals_s']['right_route_recheck'], 3.234)
            self.assertEqual(result['paired_durations_sim_s'], {'1': 38.683})
            self.assertEqual(result['event_counts']['left_timing_fallback'], 1)
            self.assertEqual(result['event_counts']['left_entry_recovered'], 1)
            self.assertEqual(result['event_counts']['forced_entry_tests'], 1)
            self.assertNotIn('right_entry_recovered', result['event_counts'])
            self.assertEqual(result['event_counts']['right_timing_fallback'], 2)
            self.assertEqual(result['event_counts']['right_reduced_passed'], 1)
            self.assertEqual(result['event_counts']['right_reduced_fallback'], 1)
            self.assertFalse(result['clocks_consistent'])
            self.assertNotIn('left_start_to_preflight', result['event_counts'])
            self.assertEqual(result['scene_sim_s'], 4.5)
            self.assertEqual(result['stage_totals_s']['table_permit'], 4)
            self.assertEqual(result['stage_totals_s']['right_leg_sim'], 2.1)
