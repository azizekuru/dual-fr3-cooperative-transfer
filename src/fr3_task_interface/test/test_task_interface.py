import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from fr3_task_interface.inventory import Inventory, InventoryError, cell_key, parse_cell
from fr3_task_interface.menu import interactive
from fr3_task_interface.simulation import launch_simulation, run_prepared
from fr3_task_interface.storage import StateStore, write_json


class InventoryTest(unittest.TestCase):
    def test_all_64_pairs_and_no_early_occupancy_update(self):
        for sr in range(1, 5):
            for sc in (1, 2):
                for tr in range(1, 5):
                    for tc in (1, 2):
                        inv = Inventory();before = copy.deepcopy(inv.data['cells'])
                        task = inv.prepare(cell_key(1, sr, sc), cell_key(2, tr, tc))
                        self.assertEqual(task['status'], 'prepared')
                        self.assertEqual(inv.data['cells'], before)
                        self.assertEqual(len(inv.data['objects']), 8)
                        inv.validate()

    def test_addresses_rejected_without_changes(self):
        for text in ('r0c1', 'r5c1', 'r1c3', '', 'r1c1;touch x'):
            with self.assertRaises(InventoryError):parse_cell(text, 1)
        with self.assertRaises(InventoryError):cell_key(1, True, 1)
        inv = Inventory();before = copy.deepcopy(inv.data)
        with self.assertRaises(InventoryError):inv.prepare('s2r1c1', 's1r1c1')
        self.assertEqual(inv.data, before)

    def test_reservations_and_cancel(self):
        inv = Inventory();task = inv.prepare('s1r1c1', 's2r3c1')
        before = copy.deepcopy(inv.data)
        for src, dst in [('s1r1c1', 's2r2c1'), ('s1r2c1', 's2r3c1')]:
            with self.assertRaises(InventoryError):inv.prepare(src, dst)
            self.assertEqual(inv.data, before)
        inv.cancel(task['id'])
        self.assertFalse(inv.reservations())
        inv.prepare('s1r1c1', 's2r3c1');inv.validate()

    def test_success_needs_matching_scene_and_object(self):
        inv = Inventory();task = inv.prepare('s1r3c1', 's2r2c2')
        inv.start(task['id'], 'scene-A');inv.validate()
        before = copy.deepcopy(inv.data)
        for scene, empty, obj in [('scene-B', True, task['object_id']),
                                  ('scene-A', False, task['object_id']),
                                  ('scene-A', True, 'wrong-object')]:
            with self.assertRaises(InventoryError):
                inv.succeed(task['id'], scene, source_empty=empty, target_object_id=obj)
            self.assertEqual(inv.data, before)
        inv.succeed(task['id'], 'scene-A', source_empty=True, target_object_id=task['object_id'])
        self.assertEqual(inv.data['cells']['s1r3c1']['state'], 'empty')
        self.assertEqual(inv.data['cells']['s2r2c2']['object_id'], task['object_id'])
        self.assertEqual(sum(c['state'] == 'occupied' for c in inv.data['cells'].values()), 8)
        inv.validate()
        with self.assertRaises(InventoryError):inv.prepare('s1r3c1', 's2r1c1')
        with self.assertRaises(InventoryError):inv.prepare('s1r1c1', 's2r2c2')
        with self.assertRaises(InventoryError):
            inv.succeed(task['id'], 'scene-A', source_empty=True, target_object_id=task['object_id'])

    def test_failure_is_uncertain_not_an_automatic_rollback(self):
        inv = Inventory();first = inv.prepare('s1r1c1', 's2r1c1')
        other = inv.prepare('s1r2c1', 's2r2c1')
        inv.start(first['id'], 'scene-A')
        with self.assertRaises(InventoryError):inv.start(other['id'], 'scene-A')
        inv.fail(first['id'], 'scene-A', 'grasp lost')
        self.assertTrue(inv.data['needs_reconciliation'])
        self.assertEqual(inv.data['cells']['s1r1c1']['state'], 'unknown')
        self.assertEqual(inv.data['cells']['s2r1c1']['state'], 'unknown')
        with self.assertRaises(InventoryError):inv.prepare('s1r4c1', 's2r4c1')
        inv.validate();Inventory(inv.data)


class StoreAndMenuTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'state.json'
        self.store = StateStore(self.path)

    def cli(self, *args, text=None):
        env = dict(os.environ, PYTHONPATH=str(ROOT) + os.pathsep + os.environ.get('PYTHONPATH', ''))
        return subprocess.run([sys.executable, '-m', 'fr3_task_interface.menu',
                               '--state', str(self.path), *args], input=text,
                              capture_output=True, text=True, env=env, timeout=10)

    def test_restart_and_preparation_only_export(self):
        task = self.store.update(lambda inv: inv.prepare('s1r3c1', 's2r2c2'))
        loaded = StateStore(self.path).read()
        self.assertEqual(loaded.data['tasks'][0]['id'], task['id'])
        destination = Path(self.temp.name) / 'requests.json'
        self.assertEqual(self.store.export_requests(destination), 1)
        payload = json.loads(destination.read_text())
        self.assertFalse(payload['execution_enabled'])
        self.assertTrue(payload['scene_synchronization_required'])
        self.assertEqual(payload['requests'][0]['source'], {'shelf': 1, 'row': 3, 'col': 1})
        with self.assertRaises(InventoryError):self.store.export_requests(self.path)

    def test_corrupt_state_and_failed_transaction_preserve_file(self):
        self.store.read();original = self.path.read_bytes()
        def bad_operation(inv):
            inv.prepare('s1r1c1', 's2r1c1')
            raise InventoryError('simulated interruption')
        with self.assertRaises(InventoryError):self.store.update(bad_operation)
        self.assertEqual(self.path.read_bytes(), original)
        self.path.write_text('{ broken')
        with self.assertRaises(InventoryError):self.store.read()
        self.assertEqual(self.path.read_text(), '{ broken')
        data = Inventory().data
        data['cells']['s1r1c2']['object_id'] = data['cells']['s1r1c1']['object_id']
        self.path.write_text(json.dumps(data))
        with self.assertRaises(InventoryError):self.store.read()

    def test_running_state_survives_restart_and_cannot_export(self):
        task = self.store.update(lambda inv: inv.prepare('s1r3c1', 's2r2c2'))
        self.store.update(lambda inv: inv.start(task['id'], 'scene-A'))
        self.assertEqual(self.store.read().data['tasks'][0]['status'], 'running')
        with self.assertRaises(InventoryError):
            self.store.export_requests(Path(self.temp.name) / 'requests.json')

    def test_interactive_menu_does_not_execute_or_move_inventory(self):
        result = self.cli(text='1\n2\nr3c1\nr2c2\n3\n0\n')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('Robot çalıştırılmadı', result.stdout)
        inv = self.store.read()
        self.assertEqual(inv.data['tasks'][0]['status'], 'prepared')
        self.assertEqual(inv.data['cells'], Inventory().data['cells'])

    def test_coordinated_menu_requires_two_and_keeps_user_order(self):
        answers = ['11', '2', 'r3c1', 'r3c2', '11', '2', 'r3c2', 'r2c1', '10', '11', '0']
        with patch('builtins.input', side_effect=answers), patch('builtins.print'), \
                patch('fr3_task_interface.menu.run_prepared') as run:
            interactive(self.store, headless=True, reduce_table_timing_points=True)
        run.assert_called_once_with(self.store, headless=True, reuse_shelf_route=True,
                                    reduce_table_timing_points=True, overlap=True,
                                    pipeline=True, early_table=True)
        self.assertEqual([(t['source'], t['target']) for t in self.store.read().data['tasks']],
                         [('s1r3c1', 's2r3c2'), ('s1r3c2', 's2r2c1')])

    def test_route_reuse_menu_toggle_applies_to_single_task_and_queue(self):
        task = self.store.update(lambda inv: inv.prepare('s1r3c1', 's2r3c2'))
        with patch('builtins.input', side_effect=['10', '8', '1', '9', '10', '9', '0']), \
                patch('fr3_task_interface.menu.run_prepared') as run, patch('builtins.print'):
            interactive(self.store, reduce_table_timing_points=True)
        self.assertEqual([call.args for call in run.call_args_list],
                         [(self.store, task['id']), (self.store,), (self.store,)])
        self.assertEqual([call.kwargs['reuse_shelf_route'] for call in run.call_args_list], [True, True, False])
        self.assertTrue(all(call.kwargs['reduce_table_timing_points'] for call in run.call_args_list))

    def test_paired_queue_requires_two_tasks_and_paired_report(self):
        self.store.update(lambda inv: inv.prepare('s1r3c1', 's2r3c1'))
        with patch('fr3_task_interface.simulation.launch_simulation') as launch:
            with self.assertRaises(InventoryError):
                run_prepared(self.store, overlap=True)
            launch.assert_not_called()
        self.store.update(lambda inv: inv.prepare('s1r3c2', 's2r3c2'))
        original = self.store.read().data

        def launch(args):
            self.assertIn('overlap:=true', args)
            settings = dict(value.split(':=', 1) for value in args if ':=' in value)
            report = Path(settings['report'])
            write_json(report, {'status':'succeeded', 'completed':2, 'mode':'sequential_single_session'})
            write_json(report.with_suffix('.state.json'), original)
            return 0

        with patch('fr3_task_interface.simulation.launch_simulation', side_effect=launch):
            with self.assertRaisesRegex(InventoryError, 'Başarı doğrulanamadı'):
                run_prepared(self.store, overlap=True)
        self.assertEqual(self.store.read().data, original)

    def test_simulation_updates_only_verified_selected_task(self):
        self._run_selected_task(False, False)

    def test_faster_free_motion_propagates_to_simulation(self):
        self._run_selected_task(True, True)

    def test_missing_free_motion_flag_preserves_inventory(self):
        self._run_selected_task(True, False)

    def test_fast_verification_propagates_to_simulation(self):
        self._run_selected_task(False, False, verify='fast', report_mode='fast')

    def test_inconsistent_verification_preserves_inventory(self):
        self._run_selected_task(False, False, verify='full', report_mode='fast')

    def test_unconfirmed_fast_verification_preserves_inventory(self):
        self._run_selected_task(False, False, verify='fast')

    def test_stage1_without_prior_speed_flags(self):
        self._run_selected_task(False, False, stage1=True, reported_stage1=True)

    def test_unconfirmed_stage1_preserves_inventory(self):
        self._run_selected_task(False, False, stage1=True)

    def test_faster_carry_with_stage1(self):
        self._run_selected_task(False, False, stage1=True, reported_stage1=True,
                                carry=True, reported_carry=True)

    def test_unconfirmed_carry_limits_preserve_inventory(self):
        self._run_selected_task(False, False, carry=True)

    def test_paired_direct_requires_pipeline_and_selected_shape(self):
        self.store.update(lambda inv: inv.prepare('s1r1c1', 's2r4c2'))
        original = self.path.read_bytes()
        for kwargs in (dict(direct_cube=True), dict(pipeline=True, overlap=True)):
            with self.assertRaisesRegex(InventoryError, 'pipeline ve nesne'):
                run_prepared(self.store, paired_direct=True, **kwargs)
        self.assertEqual(original, self.path.read_bytes())

    def test_stage3_request_and_report_match(self):
        self._run_selected_task(False, False, stage3=True, reported_stage3=True)

    def test_missing_stage3_preserves_inventory(self):
        self._run_selected_task(False, False, stage3=True)

    def test_reject_conflicting_carry_profiles(self):
        for opts in (dict(faster_carry=True, carry_stage3=True),
                     dict(carry_scale_10=True, carry_stage2=True),
                     dict(carry_scale_10=True, carry_stage3=True),
                     dict(carry_scale_10=True, faster_carry=True),
                     dict(faster_carry=True, carry_stage2=True),
                     dict(carry_stage2=True, carry_stage3=True)):
            with self.assertRaisesRegex(InventoryError, 'taşıma profili'):
                run_prepared(self.store, **opts)

    def test_scale10_report_matches(self):
        self._run_selected_task(False, False, scale10=True, reported_scale10=True)

    def test_missing_scale10_preserves_inventory(self):
        self._run_selected_task(False, False, scale10=True)

    def test_stage2_report_matches(self):
        self._run_selected_task(False, False, stage2=True, reported_stage2=True)

    def test_missing_stage2_preserves_inventory(self):
        self._run_selected_task(False, False, stage2=True)

    def test_direct_prism_report_matches_request(self):
        self._run_selected_task(False, False, prism=True, reported_prism=True)

    def test_missing_direct_prism_option_preserves_inventory(self):
        self._run_selected_task(False, False, prism=True)

    def test_direct_cylinder_option_passed_to_mixed_queue(self):
        self._run_selected_task(False, False, cylinder=True, reported_cylinder=True)

    def test_missing_direct_cylinder_option_preserves_inventory(self):
        self._run_selected_task(False, False, cylinder=True)

    def test_direct_cube_option_passed_to_mixed_queue(self):
        self._run_selected_task(False, False, direct=True, reported_direct=True)

    def test_missing_direct_cube_option_preserves_inventory(self):
        self._run_selected_task(False, False, direct=True)

    def _run_selected_task(self, fast, reported, verify='full', report_mode=None,
                           stage1=False, reported_stage1=False, carry=False, reported_carry=False,
                           direct=False, reported_direct=False, cylinder=False, reported_cylinder=False,
                           prism=False, reported_prism=False, stage3=False, reported_stage3=False,
                           stage2=False, reported_stage2=False, scale10=False, reported_scale10=False):
        store = StateStore(self.path, initial_profile='mixed')
        other = store.update(lambda inv: inv.prepare('s1r1c2', 's2r3c2'))
        source = 's1r3c1' if prism else 's1r3c2'
        selected = store.update(lambda inv: inv.prepare(source, 's2r3c1'))

        def launch(args, **kwargs):
            settings = dict(value.split(':=', 1) for value in args if ':=' in value)
            self.assertEqual(settings['task_id'], selected['id'])
            self.assertEqual(settings['shutdown_on_success'], 'true')
            self.assertEqual(settings['reuse_checked_shelf_route'], 'true')
            self.assertEqual(settings['reduce_table_timing_points'], 'true')
            self.assertEqual(settings.get('faster_free_motion'), 'true' if fast else None)
            self.assertEqual(settings['verify'], verify)
            self.assertEqual(settings.get('speed_stage1'), 'true' if stage1 else None)
            self.assertEqual(settings.get('faster_carry'), 'true' if carry else None)
            self.assertEqual(settings.get('carry_stage3'), 'true' if stage3 else None)
            self.assertEqual(settings.get('carry_stage2'), 'true' if stage2 else None)
            self.assertEqual(settings.get('carry_scale_10'), 'true' if scale10 else None)
            self.assertEqual(settings.get('direct_cube'), 'true' if direct else None)
            self.assertEqual(settings.get('direct_cylinder'), 'true' if cylinder else None)
            self.assertEqual(settings.get('direct_prism'), 'true' if prism else None)
            path = Path(settings['state'])
            current = Inventory(json.loads(path.read_bytes()))
            self.assertEqual(len(current.data['objects']), 8)
            current.start(selected['id'], 'gazebo-test')
            current.succeed(selected['id'], 'gazebo-test', source_empty=True,
                            target_object_id=selected['object_id'])
            report = Path(settings['report'])
            write_json(report, {'status': 'succeeded', 'completed': 1, 'session_id': 'gazebo-test',
                                **({'faster_free_motion': True} if reported else {}),
                                **({'verify': report_mode} if report_mode else {}),
                                **({'speed_stage1': True} if reported_stage1 else {}),
                                **({'faster_carry': True} if reported_carry else {}),
                                **({'carry_stage3': True} if reported_stage3 else {}),
                                **({'carry_stage2': True} if reported_stage2 else {}),
                                **({'carry_scale_10': True} if reported_scale10 else {}),
                                **({'direct_cube': True} if reported_direct else {}),
                                **({'direct_cylinder': True} if reported_cylinder else {}),
                                **({'direct_prism': True} if reported_prism else {}),
                                'reuse_checked_shelf_route': True,
                                'reduce_table_timing_points': True,
                                'input_sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                                'tasks': [{key: selected[key] for key in ('id', 'object_id', 'source', 'target')}
                                          | {'object_profile': 'prism60' if prism else 'cylinder40'}]})
            write_json(report.with_suffix('.state.json'), current.data)
            return 0

        with patch('fr3_task_interface.simulation.launch_simulation', side_effect=launch):
            if (fast != reported or (report_mode or 'full') != verify
                    or stage1 != reported_stage1 or carry != reported_carry or direct != reported_direct
                    or cylinder != reported_cylinder or prism != reported_prism or stage3 != reported_stage3
                    or stage2 != reported_stage2 or scale10 != reported_scale10):
                original = self.path.read_bytes()
                with self.assertRaisesRegex(InventoryError, 'Başarı doğrulanamadı'):
                    run_prepared(store, selected['id'], headless=True, reuse_shelf_route=True,
                                 reduce_table_timing_points=True, faster_free_motion=fast, verify=verify,
                                 speed_stage1=stage1, faster_carry=carry, direct_cube=direct, direct_cylinder=cylinder,
                                 direct_prism=prism, carry_stage3=stage3, carry_stage2=stage2,
                                 carry_scale_10=scale10)
                self.assertEqual(original, self.path.read_bytes())
                return
            run_prepared(store, selected['id'], headless=True, reuse_shelf_route=True,
                         reduce_table_timing_points=True, faster_free_motion=fast, verify=verify,
                         speed_stage1=stage1, faster_carry=carry, direct_cube=direct, direct_cylinder=cylinder,
                         direct_prism=prism, carry_stage3=stage3, carry_stage2=stage2,
                         carry_scale_10=scale10)
        result = store.read().data
        self.assertEqual(result['cells'][source]['state'], 'empty')
        self.assertEqual(result['cells']['s2r3c1']['object_id'], selected['object_id'])
        self.assertEqual(result['tasks'][0], other)

    def test_failed_simulation_and_unsupported_object_preserve_inventory(self):
        def prepare_unsupported(inv):
            inv.data['objects']['cube_r1c1']['dimensions_m'] = [.05, .05, .05]
            return inv.prepare('s1r1c1', 's2r3c1')

        cube = self.store.update(prepare_unsupported)
        self.store.update(lambda inv: inv.set_object_definition('s1r1c2', 'prism60'))
        prism = self.store.update(lambda inv: inv.prepare('s1r1c2', 's2r3c2'))
        original = self.path.read_bytes()
        with patch('fr3_task_interface.simulation.launch_simulation') as launch:
            with self.assertRaises(InventoryError):
                run_prepared(self.store, cube['id'])
            launch.assert_not_called()
            launch.return_value = 1
            with self.assertRaises(InventoryError):
                run_prepared(self.store, prism['id'])
        self.assertEqual(self.path.read_bytes(), original)

    def test_incomplete_queue_preserves_input_and_does_not_select_one_task(self):
        store = StateStore(self.path, initial_profile='mixed')
        store.update(lambda inv: inv.prepare('s1r3c1', 's2r3c2'))
        store.update(lambda inv: inv.prepare('s1r3c2', 's2r3c1'))
        original = self.path.read_bytes()

        def launch(args):
            settings = dict(value.split(':=', 1) for value in args if ':=' in value)
            self.assertNotIn('task_id', settings)
            report = Path(settings['report'])
            write_json(report, {'status': 'failed', 'completed': 1, 'failure': 'Second task failed'})
            write_json(report.with_suffix('.state.json'), {})
            return 0

        with patch('fr3_task_interface.simulation.launch_simulation', side_effect=launch):
            with self.assertRaisesRegex(InventoryError, 'Second task failed'):
                run_prepared(store, headless=True)
        self.assertEqual(self.path.read_bytes(), original)

    def test_simulation_reaps_worker_after_launch_exits(self):
        worker_file = self.path.with_name('worker.pid')
        wrapper = (
            'import subprocess,sys; from pathlib import Path; '
            'p=subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"]); '
            'Path(sys.argv[1]).write_text(str(p.pid))'
        )
        self.assertEqual(launch_simulation([sys.executable, '-c', wrapper, str(worker_file)]), 0)
        status_path = Path('/proc') / worker_file.read_text() / 'status'
        try:
            status = status_path.read_text()
        except FileNotFoundError:
            return
        self.assertIn('State:\tZ', status)

    def test_simulation_stops_worker_in_separate_session(self):
        worker_file = self.path.with_name('detached.pid')
        wrapper = (
            'import subprocess,sys; from pathlib import Path; '
            'p=subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"], start_new_session=True); '
            'Path(sys.argv[1]).write_text(str(p.pid))'
        )
        self.assertEqual(launch_simulation([sys.executable, '-c', wrapper, str(worker_file)]), 0)
        status_path = Path('/proc') / worker_file.read_text() / 'status'
        try:
            status = status_path.read_text()
        except FileNotFoundError:
            return
        self.assertIn('State:\tZ', status)

    def test_export_enter_uses_default_and_reports_full_path(self):
        result = self.cli(text='2\nr3c1\nr2c1\n5\n\n0\n')
        destination = self.path.with_name('requests.json')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(f'kaydedildi: {destination}', result.stdout)
        self.assertEqual(len(json.loads(destination.read_text())['requests']), 1)

    def test_accidental_word_is_not_written_as_filename(self):
        destination = Path(self.temp.name) / 'ne'
        destination.write_text('existing user file')
        result = self.cli(text=f'5\n{destination}\n0\n')
        self.assertIn('Dosya adı .json ile bitmeli', result.stdout)
        self.assertEqual(destination.read_text(), 'existing user file')
        self.assertFalse(self.path.with_name('requests.json').exists())

    def test_two_processes_cannot_reserve_same_source(self):
        self.store.read()
        env = dict(os.environ, PYTHONPATH=str(ROOT) + os.pathsep + os.environ.get('PYTHONPATH', ''))
        jobs = [subprocess.Popen([sys.executable, '-m', 'fr3_task_interface.menu', '--state',
                                  str(self.path), '--prepare', 'r1c1', target],
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, env=env)
                for target in ('r1c1', 'r2c2')]
        for job in jobs:job.communicate(timeout=10)
        self.assertEqual(sorted(job.returncode for job in jobs), [0, 2])
        self.assertEqual(len(self.store.read().data['tasks']), 1)


if __name__ == '__main__':
    unittest.main()
