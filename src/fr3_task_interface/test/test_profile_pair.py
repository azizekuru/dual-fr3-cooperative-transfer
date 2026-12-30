import argparse
import csv
import json
from pathlib import Path
import runpy
import tempfile
import unittest
import os
import subprocess
from unittest.mock import patch


profile = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts' / 'profile_pair.py'))


class ProfilePairTest(unittest.TestCase):
    def test_transit_metrics_separate_rehearsal_and_execution(self):
        records = profile['transit_metrics']([
            '[queue_right_0]: TRANSIT PREVIEW READY: fraction=0.75 wall=3.723 s',
            '[queue_right_0]: TRANSIT PREVIEW WAIT: wall=0.102 s',
            '[queue_right_0]: TRANSIT PREVIEW CHECKED: leg=2',
            '[queue_right_0]: TRANSIT PREVIEW REPLAN: leg=4 (changed)',
            '[queue_right_0]: RIGHT SHELF LEG REUSED: leg=4',
            '[queue_right_1]: TRANSIT PREVIEW FALLBACK: no screening candidate'])
        self.assertEqual(records[0], dict(plan_s=3.723, wait_s=.102, checked=[2], replan=[4]))
        self.assertEqual(records[1]['fallback'], 'no screening candidate')
        self.assertEqual(profile['transit_metrics']([]), {})

    def test_entry_preview_overlap(self):
        records = profile['preview_metrics']([
            '[12.0] [queue_left_1]: ENTRY PREVIEW READY: wall=0.500 s',
            '[11.8] [paired_motion]: PAIRED START: segment=0 duration=3.0 sim s',
            '[18.0] [paired_motion]: PAIRED PASSED: segment=0 overlap_samples=100',
            '[19.0] [queue_left_1]: ENTRY PREVIEW REUSED: check=0.120 s',
            '[40.0] [queue_left_2]: ENTRY PREVIEW READY: wall=0.450 s',
            '[41.0] [paired_motion]: PAIRED START: segment=8 duration=2.0 sim s',
            '[45.0] [paired_motion]: PAIRED PASSED: segment=8 overlap_samples=90',
            '[46.0] [queue_left_2]: ENTRY PREVIEW FALLBACK: start mismatch'])
        self.assertAlmostEqual(records[1]['overlap_s'], .2)
        self.assertEqual(records[1]['check_s'], .12)
        self.assertEqual(records[2]['overlap_s'], 0)
        self.assertIn('fallback', records[2])
        self.assertNotIn('check_s', records[2])

    def test_turn_timing_events(self):
        parse = profile['turn_attempt']
        self.assertEqual(parse('[queue_right_2]: RIGHT TURN REDUCED TIMING PASSED: raw=2692 input=338 wall=0.346 s'),
                         dict(task=2, reduced=True, raw=2692, timing_points=338, wall_s=.346))
        self.assertEqual(parse('[queue_right_1]: RIGHT TURN REDUCED TIMING FALLBACK: jump'),
                         dict(task=1, reduced=False, reason='jump'))
        self.assertIsNone(parse('[queue_right_1]: RIGHT WRIST REDUCED TIMING FALLBACK: jump'))

    def test_finger_metrics(self):
        result = profile['finger_metrics']([
            '[queue_left_1]: FINGER SETTLE: early=1 wait_ms=140.0',
            'PRISM FINGERS: 20 / 20 mm',
            '[queue_right_0]: FINGER SETTLE: early=0 wait_ms=500.0'])
        self.assertEqual(result, dict(commands=2, early=1, wait_s=.64))

    def test_seating_metrics_first_contact(self):
        result = profile['seating_metrics']([
            '[10.0] [queue_left_1]: PRISM SEAT step=0 gap=2 mm contact=0',
            '[10.1] [queue_left_1]: ADAPTIVE SEAT: gap=2 mm',
            '[11.0] [queue_right_0]: PRISM SHELF SEAT step=0 gap=0 mm support=1',
            '[12.5] [queue_left_1]: PRISM SEAT step=1 gap=0 mm contact=1',
            '[14.5] [queue_left_1]: PRISM SEAT step=2 gap=0 mm contact=1'])
        self.assertEqual(result['adaptive'], ['queue_left_1'])
        self.assertEqual(result['first_contact']['queue_left_1'], dict(steps=1, seconds=2.5))
        self.assertEqual(result['first_contact']['queue_right_0']['steps'], 0)

    def test_alignment_options(self):
        parser = argparse.ArgumentParser(exit_on_error=False)
        profile['alignment_options'](parser)
        self.assertEqual(parser.parse_args([]).align_scale, .030)
        self.assertEqual(parser.parse_args(['--faster-table-align']).align_scale, .045)
        self.assertEqual(parser.parse_args(['--table-align-060']).align_scale, .060)
        self.assertEqual(parser.parse_args(['--table-align-080']).align_scale, .080)
        for other in ('--faster-table-align', '--table-align-060'):
            with self.assertRaises(argparse.ArgumentError):
                parser.parse_args([other, '--table-align-080'])
        with self.assertRaises(argparse.ArgumentError):
            parser.parse_args(['--faster-table-align', '--table-align-060'])

    def test_crossing_mode_and_timing_are_matched_by_task(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n')
            (folder/'run.log').write_text(
                '[queue_left_0]: TABLE CROSS TIMING: adaptive=1 mode=adaptive dz_mm=-0.123456 angle_rad=0.00000001 distance_m=0.626500 points=6265\n'
                '[queue_left_1]: TABLE CROSS TIMING: adaptive=1 mode=full dz_mm=1.020000 angle_rad=0.00000000 distance_m=0.400000 points=4001\n'
                '[queue_left_1]: LEFT TABLE CARRY PLAN TIMING: wall=8.482 s\n'
                '[queue_left_0]: LEFT TABLE CARRY PLAN TIMING: wall=1.825 s\n')
            rows = profile['summarize'](folder)['table_crossings']
            self.assertTrue(rows['0']['enabled'])
            self.assertEqual(rows['0']['dz_mm'], -.123456)
            self.assertEqual(rows['0']['mode'], 'adaptive')
            self.assertEqual(rows['0']['wall_s'], 1.825)
            self.assertEqual(rows['1']['mode'], 'full')
            self.assertEqual(rows['1']['wall_s'], 8.482)

    def test_wrist_preflight_is_separate_from_shelf_transit(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded', reduce_wrist_timing=True)))
            (folder/'events.csv').write_text('monotonic_s,event\n')
            (folder/'run.log').write_text(
                '[queue_right_0]: RIGHT WRIST REDUCED TIMING PASSED: raw=4489 input=562 wall=0.401 s\n'
                '[queue_right_0]: RIGHT SHELF REDUCED TIMING PASSED: raw=5319 input=666 wall=0.410 s\n'
                '[queue_right_1]: RIGHT WRIST REDUCED TIMING FALLBACK: path rejected\n')
            with patch('builtins.print') as output:
                result = profile['summarize'](folder)
            self.assertEqual(result['wrist_attempts'], [
                dict(task=0, reduced=True, raw=4489, timing_points=562, wall_s=.401),
                dict(task=1, reduced=False, reason='path rejected')])
            self.assertIn('azaltılmış giriş 1/2, tam hesaba dönüş 1', str(output.call_args_list))

    def test_alignment_timing_distinguishes_preflight_and_full_retry(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n')
            (folder/'run.log').write_text(
                '[queue_left_0]: LEFT ALIGN REDUCED TIMING PASSED: execution=0 raw=4489 input=562 wall=0.4 s\n'
                '[queue_left_0]: LEFT ALIGN REDUCED TIMING FALLBACK: execution=1 reason=path\n'
                '[queue_left_1]: LEFT TABLE REDUCED TIMING PASSED: execution=1 raw=4316 input=541 wall=0.3 s\n'
                '[queue_left_1]: LEFT ALIGN REDUCED TIMING PASSED: execution=1 raw=4489 input=562 wall=0.4 s\n')
            with patch('builtins.print') as output:
                result = profile['summarize'](folder)
            self.assertEqual(result['alignment_attempts'], [
                dict(task=0, execution=False, reduced=True),
                dict(task=0, execution=True, reduced=False),
                dict(task=1, execution=True, reduced=True)])
            self.assertIn('azaltılmış giriş 1/2', str(output.call_args_list))
            self.assertIn('tam hesaba dönüş 1', str(output.call_args_list))

    def test_route_buffers_by_actor(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n')
            row = ('[queue_left_0]: ROUTE PROFILE: points=640 compact=1 reduced=1 '
                   'fine=0.300000 validate=0.100000 buffers=0.010000 timing_checks=0.020000\n')
            (folder/'run.log').write_text(row + row.replace('reduced=1','reduced=0') +
                                          row.replace('left','right') + row.replace('left','park'))
            profiles = profile['summarize'](folder)['route_profiles']
            self.assertEqual(set(profiles), {'left_0','right_0'})
            self.assertEqual(profiles['left_0']['points'], 1280)
            self.assertEqual(profiles['left_0']['reduced'], 1)
            self.assertAlmostEqual(profiles['left_0']['buffers_s'], .02)
            self.assertAlmostEqual(profiles['right_0']['fine_s'], .3)
            verify = profile['compact_routes_verified']
            self.assertTrue(verify(profiles, 1))
            self.assertFalse(verify(profiles, 2))
            (folder/'run.log').write_text(row + row.replace('left','right') + row.replace('compact=1','compact=0'))
            self.assertFalse(verify(profile['summarize'](folder)['route_profiles'], 1))

    def test_lift_measurements_follow_actors_across_overlapping_tasks(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n1,PAIRED START: segment=2 duration=7.811 sim s\n')
            (folder/'run.log').write_text(
                '[queue_left_1]: PICK LIFT PLAN: scale=0.030 duration=7.811 sim s\n'
                '[queue_right_0]: PICK LIFT PLAN: scale=0.030 duration=3.110 sim s\n'
                '[queue_right_0]: PRISM RIGHT PICK HOLD PASSED: width=60 mm lift=39.980 mm hold=0.6 sim s max_drift=0.525 mm max_angle=0.001 deg\n'
                '[queue_left_1]: PRISM PICK HOLD PASSED: rise=39.997 mm hold=0.6 sim s max_drift=0.522 mm max_angle=0.000 deg\n')
            with patch('builtins.print') as output:
                lifts = profile['summarize'](folder)['pick_lifts']
            self.assertIn('Ortak kaldırma #2 — 7.811 sim s', str(output.call_args_list))
            self.assertEqual(lifts['right_0']['max_drift_mm'], .525)
            self.assertEqual(lifts['left_1']['rise_mm'], 39.997)
            verify = profile['fast_lifts_verified']
            self.assertFalse(verify(lifts, 2))
            lifts.update(left_0=lifts['left_1'].copy(), right_1=lifts['right_0'].copy())
            self.assertTrue(verify(lifts, 2))
            lifts['left_0']['scale'] = .020
            self.assertFalse(verify(lifts, 2))
            lifts['left_0'] = dict(scale=.030)
            self.assertFalse(verify(lifts, 2))

    def test_empty_retreats_match_next_alignment(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n1,PAIRED START: segment=7 duration=8.898 sim s\n')
            (folder/'run.log').write_text(
                '[queue_left_0]: EMPTY RETREAT PLAN: scale=0.060 duration=3.100 sim s\n'
                '[queue_left_1]: TABLE ALIGN PLAN: scale=0.060 duration=8.898 sim s\n'
                '[queue_right_0]: EMPTY RETREAT PLAN: scale=0.045 duration=4.900 sim s\n')
            with patch('builtins.print') as output:
                result = profile['summarize'](folder)
            plans = result['empty_retreats']
            self.assertEqual(plans['right_0']['planned_sim_s'], 4.9)
            self.assertIn('sonraki hizalama 8.90 sim s, ortak #7 8.90 sim s', str(output.call_args_list))
            self.assertTrue(profile['fast_retreats_verified'](plans, 1))
            self.assertFalse(profile['fast_retreats_verified'](plans, 2))
            plans['left_0']['scale'] = .04
            self.assertFalse(profile['fast_retreats_verified'](plans, 1))

    def test_shelf_exit_matches_left_hold_and_paired_segment(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded', trio=True)))
            (folder/'events.csv').write_text(
                'monotonic_s,event\n1,PAIRED START: segment=3 duration=7.997 sim s\n'
                '2,PAIRED START: segment=11 duration=4.551 sim s\n')
            (folder/'run.log').write_text(
                '[queue_left_1]: SHELF EXIT PLAN: scale=0.040 duration=3.111 sim s\n'
                '[queue_left_2]: SHELF EXIT PLAN: scale=0.040 duration=3.900 sim s\n'
                '[queue_left_1]: PRISM RETREAT HOLD PASSED: exit=119.986 mm max_drift=0.552 mm\n')
            with patch('builtins.print') as output:
                result = profile['summarize'](folder)
            self.assertEqual(result['shelf_exits']['1'], dict(scale=.04, planned_sim_s=3.111, max_drift_mm=.552))
            self.assertNotIn('max_drift_mm', result['shelf_exits']['2'])
            self.assertIn('sol plan 3.11 sim s, ortak #3 8.00 sim s', str(output.call_args_list))
            self.assertIn('sol plan 3.90 sim s, ortak #11 4.55 sim s', str(output.call_args_list))

    def test_grasp_entry_plans_are_separate_from_joint_duration(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n1,PAIRED START: segment=1 duration=5.000 sim s\n')
            (folder/'run.log').write_text(
                '[queue_left_1]: GRASP ENTRY PLAN: scale=0.045 duration=3.111 sim s\n'
                '[queue_right_0]: GRASP ENTRY PLAN: scale=0.045 duration=4.900 sim s\n')
            result = profile['summarize'](folder)
            self.assertEqual(result['grasp_entries']['left_1'], dict(scale=.045, planned_sim_s=3.111))
            self.assertEqual(result['grasp_entries']['right_0']['planned_sim_s'], 4.9)
            self.assertEqual(result['paired_durations_sim_s']['1'], 5.)

    def test_alignment_plan_is_separate_from_paired_execution(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder/'profile.json').write_text(json.dumps(dict(
                process_s=10, wall_s=10, measured_s=0, result='succeeded')))
            (folder/'events.csv').write_text('monotonic_s,event\n1,PAIRED START: segment=7 duration=15.000 sim s\n')
            (folder/'run.log').write_text(
                '[queue_left_0]: TABLE ALIGN PLAN: scale=0.045 duration=9.110 sim s\n'
                '[queue_left_1]: TABLE ALIGN PLAN: scale=0.045 duration=10.850 sim s\n')
            result = profile['summarize'](folder)
            self.assertEqual(result['table_alignments']['1'], dict(scale=.045, planned_sim_s=10.85))
            self.assertEqual(result['paired_durations_sim_s']['7'], 15.)

    def test_seed_requires_matching_paired_actor_and_seven_finite_joints(self):
        keys = ['prism60_s1r3c1', 'cylinder40_s1r3c2', 'cube40_s1r1c1']
        candidates = {}
        for actor in ['queue_left_0', 'queue_left_3', 'queue_right_1']:
            profile['record_seed'](f'[{actor}]: PREGRASP SEED CANDIDATE: 1 2 3 0 0 0 0', keys, candidates)
        prefix = '[queue_left_1]: PREGRASP SEED CANDIDATE: '
        for tail in ['oops', '1 2', '1 2 3 0 0 0 nan', '1 2 3 0 0 0 inf']:
            profile['record_seed'](prefix + tail, keys, candidates)
        self.assertEqual(candidates, {})
        profile['record_seed'](prefix + '1 2 3 -2.1 0 0 0', keys, candidates)
        self.assertEqual(candidates, {keys[1]: [1, 2, 3, -2.1, 0, 0, 0]})

    def test_seed_cache_only_updates_after_complete_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'seeds.json'
            keys = ['prism60_s1r3c1', 'cylinder40_s1r3c2']
            other = {'cube40_s1r3c2': [1.0]*7}
            path.write_text(json.dumps(other))
            candidates = {keys[1]: [0.1]*7}
            profile['save_seeds'](path, keys, candidates, False)
            self.assertEqual(profile['load_seeds'](path), other)
            profile['save_seeds'](path, keys, candidates, True)
            self.assertEqual(profile['load_seeds'](path), {**other, **candidates})
            profile['save_seeds'](path, keys, {}, True)
            self.assertEqual(profile['load_seeds'](path), other)
            path.write_text('{')
            self.assertEqual(profile['load_seeds'](path), {})

    @patch('subprocess.run')
    def test_default_graphics_never_probes(self, run):
        self.assertEqual(profile['graphics_environment'](False), (None, None))
        run.assert_not_called()

    @patch('subprocess.run')
    def test_nvidia_scoped_to_child(self, run):
        renderer = 'D3D12 (NVIDIA GeForce RTX 3050 Laptop GPU)'
        run.return_value = subprocess.CompletedProcess([], 0, f'    Accelerated: yes\nOpenGL renderer string: {renderer}\n')
        before = os.environ.copy()
        child, detected = profile['graphics_environment'](True)
        self.assertEqual(os.environ.copy(), before)
        self.assertEqual(detected, renderer)
        self.assertEqual(child['GALLIUM_DRIVER'], 'd3d12')
        self.assertEqual(child['MESA_D3D12_DEFAULT_ADAPTER_NAME'], 'NVIDIA')
        self.assertEqual(child.get('LC_ALL'), before.get('LC_ALL'))

    @patch('subprocess.run')
    def test_graphics_probe_failures(self, run):
        output = 'Accelerated: yes\nOpenGL renderer string: D3D12 (NVIDIA)'
        run.side_effect = [FileNotFoundError(), subprocess.TimeoutExpired('glxinfo', 8),
                           subprocess.CompletedProcess([], 1, output),
                           subprocess.CompletedProcess([], 0, output.replace('yes', 'no')),
                           subprocess.CompletedProcess([], 0, output.replace('NVIDIA', 'Intel'))]
        with patch.dict(os.environ, GALLIUM_DRIVER='d3d12', MESA_D3D12_DEFAULT_ADAPTER_NAME='NVIDIA'):
            for _ in range(5):
                child, renderer = profile['graphics_environment'](True)
                self.assertIsNone(renderer)
                self.assertNotIn('GALLIUM_DRIVER', child)
                self.assertNotIn('MESA_D3D12_DEFAULT_ADAPTER_NAME', child)
                self.assertEqual(os.environ['GALLIUM_DRIVER'], 'd3d12')

    def test_phase_rates_need_ordered_complete_clock_data(self):
        rates = profile['phase_rates']
        events = [dict(event='QUEUE SCENE VERIFIED:', monotonic_s='2', sim_s='1')]
        for i in range(3):
            events.append(dict(event=f'[queue_right_{i}]: PRISM OBJECT BINDING:',
                               monotonic_s=str(4+2*i), sim_s=str(2+i)))
        events.append(dict(event='QUEUE SCENE VERIFIED:', monotonic_s='12', sim_s='5'))
        self.assertEqual([p['rtf'] for p in rates(events, 3)], [.5, .5, .5, .25])
        self.assertEqual(rates(events[:-1], 3), [])
        events[2]['sim_s'] = '0'
        self.assertEqual(rates(events, 3), [])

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
