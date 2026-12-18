import copy
import unittest
from concurrent.futures import ThreadPoolExecutor
import time
import io
import json
import tempfile
from pathlib import Path
from contextlib import redirect_stdout, redirect_stderr
from unittest.mock import patch
from fr3_task_interface.queue_check import main
from fr3_task_interface.inventory import CELLS, Inventory, InventoryError
from fr3_task_interface.pipeline import EVIDENCE, Pipeline, PipelineError, logical_replay


def inventory(count):
    inv = Inventory()
    for source, target in zip(CELLS[:count], CELLS[8:8+count]):
        inv.prepare(source, target)
    return inv


def start(queue, stage):
    proposal = next(p for p in queue.proposals() if p.stage == stage)
    return queue.start(proposal, lambda _snapshot, _proposal: True)


def finish(queue, action):
    queue.complete(action, dict.fromkeys(EVIDENCE[action.proposal.stage], True))


class PipelineTests(unittest.TestCase):
    def test_one_two_and_full_eight_task_queues_drain_and_park(self):
        for count in (1, 2, 8):
            inv = inventory(count);original = copy.deepcopy(inv.data)
            report = logical_replay(inv.data)
            self.assertTrue(report['final']['done'])
            self.assertEqual(len(report['final']['parked']), 2)
            self.assertEqual(sum(t['status'] == 'succeeded' for t in report['final']['tasks']), count)
            for task in report['final']['tasks']:
                self.assertEqual(report['final']['cells'][task['source']]['state'], 'empty')
                self.assertEqual(report['final']['cells'][task['target']]['object_id'], task['object_id'])
            self.assertEqual(inv.data, original)
            self.assertFalse(report['motion_connected'])
            self.assertFalse(report['physical_transfer_validated'])
            self.assertEqual(report['overlap_in_logical_schedule'], count > 1)

    def test_next_source_pick_overlaps_right_table_pick(self):
        queue = Pipeline(inventory(3).data)
        first = start(queue, 'pick_source');finish(queue, first)
        table = start(queue, 'place_table')
        self.assertIsNone(queue.table)
        finish(queue, table)
        right = start(queue, 'pick_table')
        left = start(queue, 'pick_source')
        self.assertEqual(queue.shared_owner, 'right')
        self.assertEqual(set(queue.active), {'left', 'right'})
        self.assertEqual(queue.table, right.proposal.task_id)
        finish(queue, left)
        self.assertFalse(any(p.stage == 'place_table' for p in queue.proposals()))
        finish(queue, right)
        self.assertIsNone(queue.table)
        a = start(queue, 'place_target')
        b = start(queue, 'place_table')
        self.assertEqual(queue.shared_owner, 'left')
        self.assertEqual(set(queue.active), {'left', 'right'})
        # A target remains empty until verified release AND retreat complete.
        target = queue.tasks[a.proposal.task_id]['target']
        self.assertEqual(queue.cells[target]['state'], 'empty')
        finish(queue, b);finish(queue, a)
        self.assertEqual(queue.cells[target]['state'], 'occupied')

    def test_motion_check_absent_or_rejected_has_no_side_effects(self):
        queue = Pipeline(inventory(2).data);proposal = queue.proposals()[0]
        before = queue.snapshot()
        for checker in (None, lambda *_: False, lambda *_: 1):
            with self.assertRaises(PipelineError):
                queue.start(proposal, checker)
            self.assertEqual(queue.snapshot(), before)

    def test_checker_receives_active_other_arm_and_object_identity(self):
        queue = Pipeline(inventory(2).data)
        finish(queue, start(queue, 'pick_source'))
        finish(queue, start(queue, 'place_table'))
        right = start(queue, 'pick_table')
        seen = []
        def checker(snapshot, proposal):
            seen.append((snapshot, proposal));return True
        left = queue.start(next(p for p in queue.proposals() if p.stage == 'pick_source'), checker)
        self.assertEqual(seen[0][0]['active']['right']['token'], right.token)
        self.assertNotEqual(left.proposal.object_id, right.proposal.object_id)
        self.assertIn(left.proposal.object_id, seen[0][0]['objects'])

    def test_racing_starts_cannot_reserve_arm_twice(self):
        queue = Pipeline(inventory(2).data);proposal = queue.proposals()[0]
        def check(*_):
            time.sleep(.01);return True
        def attempt(_):
            try:
                return queue.start(proposal, check)
            except PipelineError:
                return None
        with ThreadPoolExecutor(max_workers=8) as pool:
            started = list(pool.map(attempt, range(8)))
        self.assertEqual(sum(a is not None for a in started), 1)
        self.assertEqual(len(queue.active), 1)
        self.assertEqual(len(queue.events), 1)

    def test_stale_and_duplicate_completions_cannot_change_state(self):
        queue = Pipeline(inventory(2).data);proposal = queue.proposals()[0]
        action = queue.start(proposal, lambda *_: True)
        with self.assertRaises(PipelineError):
            queue.start(proposal, lambda *_: True)
        finish(queue, action);before = queue.snapshot()
        with self.assertRaises(PipelineError):
            finish(queue, action)
        self.assertEqual(queue.snapshot(), before)

    def test_completion_from_previous_session_cannot_finish_new_action(self):
        data = inventory(2).data
        old = Pipeline(data);old_action = start(old, 'pick_source')
        new = Pipeline(data);new_action = start(new, 'pick_source')
        self.assertEqual(old_action.token, new_action.token)
        self.assertNotEqual(old_action.session_id, new_action.session_id)
        before = new.snapshot()
        with self.assertRaises(PipelineError):
            finish(new, old_action)
        self.assertEqual(new.snapshot(), before)

    def test_missing_zone_clearance_halts_both_active_arms(self):
        queue = Pipeline(inventory(3).data)
        finish(queue, start(queue, 'pick_source'))
        finish(queue, start(queue, 'place_table'))
        right = start(queue, 'pick_table');left = start(queue, 'pick_source')
        with self.assertRaises(PipelineError):
            queue.complete(right, {'grasp_verified': True, 'lift_verified': True})
        self.assertEqual(queue.fault['stop_required'], ['left', 'right'])
        self.assertTrue(queue.fault['needs_reconciliation'])
        self.assertEqual(queue.proposals(), ())
        self.assertFalse(queue.done)
        for action in (left, right):
            with self.assertRaises(PipelineError):
                finish(queue, action)
            task = queue.tasks[action.proposal.task_id]
            self.assertEqual(queue.cells[task['target']]['state'], 'unknown')

    def test_invalid_duplicate_destination_rejected(self):
        data = inventory(2).data
        data['tasks'][1]['target'] = data['tasks'][0]['target']
        with self.assertRaises(InventoryError):
            Pipeline(data)

    def test_empty_queue_needs_no_motion(self):
        queue = Pipeline(inventory(0).data)
        self.assertTrue(queue.done)
        self.assertEqual(queue.proposals(), ())

    def test_running_or_uncertain_inventory_cannot_be_queued(self):
        inv = inventory(1)
        inv.start(inv.data['tasks'][0]['id'], 'test-scene')
        with self.assertRaises(PipelineError):
            Pipeline(inv.data)
        uncertain = inventory(1).data;uncertain['needs_reconciliation'] = True
        with self.assertRaises(PipelineError):
            Pipeline(uncertain)

    def test_snapshot_does_not_expose_mutable_internal_state(self):
        queue = Pipeline(inventory(2).data);before = queue.snapshot()
        snapshot = queue.snapshot();snapshot['tasks'].clear();snapshot['cells'].clear()
        self.assertEqual(queue.snapshot(), before)

    def test_cli_reads_prepared_tasks_without_changing_inventory(self):
        with tempfile.TemporaryDirectory() as folder:
            state = Path(folder)/'state.json';out = Path(folder)/'report.json'
            state.write_text(json.dumps(inventory(3).data), encoding='utf-8')
            original = state.read_bytes()
            with patch('sys.argv', ['queue_check', '--state', str(state), '--out', str(out)]), redirect_stdout(io.StringIO()):
                main()
            self.assertEqual(state.read_bytes(), original)
            report = json.loads(out.read_text(encoding='utf-8'))
            self.assertEqual(report['task_count'], 3)
            self.assertFalse(report['physical_transfer_validated'])
            self.assertTrue(report['final']['done'])
            for destination in (state, out):
                previous = destination.read_bytes()
                with patch('sys.argv', ['queue_check', '--state', str(state), '--out', str(destination)]), redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        main()
                self.assertEqual(error.exception.code, 1)
                self.assertEqual(destination.read_bytes(), previous)


if __name__ == '__main__':
    unittest.main()
