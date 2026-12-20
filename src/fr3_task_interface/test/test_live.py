from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from fr3_task_interface.inventory import Inventory
from fr3_task_interface.live import run_live
from fr3_task_interface.storage import StateStore, write_json


class LiveTransferTest(unittest.TestCase):
    def test_live_rejects_stale_cells_and_commits_another_transfer_in_same_session(self):
        with tempfile.TemporaryDirectory() as temporary:
            store = StateStore(Path(temporary) / 'state.json', initial_profile='mixed')
            store.update(lambda inventory: inventory.prepare('s1r3c1', 's2r3c2'))
            sent = []
            displayed = []

            @contextmanager
            def fake_simulation(command, output):
                snapshot = Path(next(arg.split(':=', 1)[1] for arg in command if arg.startswith('state:=')))
                report = snapshot.with_name('report.json')
                request = snapshot.with_name('request.json')
                state = Inventory(json.loads(snapshot.read_text()))
                self.assertIn('live:=true', command)
                completed = 0

                def finish(task, request_id=None):
                    nonlocal completed
                    state.start(task['id'], 'same-scene')
                    state.succeed(task['id'], 'same-scene', source_empty=True, target_object_id=task['object_id'])
                    completed += 1
                    write_json(report.with_suffix('.state.json'), state.data)
                    write_json(report, {'input_sha256': hashlib.sha256(snapshot.read_bytes()).hexdigest(),
                                        'status': 'idle', 'request_id': request_id, 'completed': completed})

                class Process:
                    def poll(self):
                        if request.exists():
                            data = json.loads(request.read_text())
                            request.unlink()
                            sent.append((data['source'], data['target']))
                            finish(state.prepare(data['source'], data['target']), data['id'])
                        return None

                    def wait(self, timeout):
                        assert json.loads(request.read_text()) == {'close': True}
                        return 0

                finish(state.data['tasks'][0])
                yield Process()

            choices = ['r3c1', 'r4c1', 'r2c1', 'r3c2', 'r2c1', 'r4c1', '']
            with (
                patch('fr3_task_interface.live.simulation_process', fake_simulation),
                patch('builtins.input', side_effect=choices),
            ):
                run_live(store, lambda inventory: displayed.append(inventory.data))

            self.assertEqual(sent, [('s1r2c1', 's2r4c1')])
            self.assertEqual(len(displayed), 2)
            final = store.read().data
            self.assertEqual([task['scene_id'] for task in final['tasks']], ['same-scene'] * 2)
            self.assertEqual([task['status'] for task in final['tasks']], ['succeeded'] * 2)
            self.assertEqual(final['cells']['s2r4c1']['object_id'], 'object_r2c1')
