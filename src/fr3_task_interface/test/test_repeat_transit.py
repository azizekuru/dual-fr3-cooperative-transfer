import csv
import json
import os
from pathlib import Path
import runpy
import subprocess
import tempfile
import unittest
from unittest.mock import patch


runner = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts' / 'repeat_transit.py'))


class TransitTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(tmp.name)
        self.data = dict(result='succeeded', transitions_verified=True, wall_s=700.,
                         event_counts=dict(paired_segments=16, right_route_recheck=3),
                         stage_totals_s=dict(right_route_recheck=6.),
                         transit_previews={str(i): dict(checked=[2,4,5], wait_s=.25) for i in range(3)})

    def simulate(self, cmd):
        self.assertIn('--preview-transit', cmd)
        self.assertNotIn('--preview-entry', cmd)
        self.assertIn('--nvidia', cmd)
        folder = Path(cmd[-1])
        folder.mkdir()
        (folder/'summary.json').write_text(json.dumps(self.data))
        return subprocess.CompletedProcess(cmd, 0)

    def test_two_runs(self):
        with patch('sys.argv', ['repeat_transit.py','--nvidia']), patch('subprocess.run', self.simulate):
            runner['main']()
        with next(Path('log').glob('*/results.csv')).open() as file:
            rows = list(csv.DictReader(file))
        self.assertEqual(len(rows), 2)
        self.assertNotEqual(rows[0]['folder'], rows[1]['folder'])
        self.assertEqual(rows[1]['preview_complete'], 'True')
        self.assertEqual(rows[0]['recheck_with_wait_s'], '6.75')

    def test_fallback_is_not_full_reuse(self):
        self.data['transit_previews']['1'] = dict(checked=[2,2,5], replan=[4], wait_s=0)
        (Path('summary.json')).write_text(json.dumps(self.data))
        row = runner['result'](Path('.'), 0)
        self.assertTrue(row['passed'])
        self.assertFalse(row['preview_complete'])
        self.assertEqual(row['checked'], 8)

    def test_failure_stops_batch(self):
        with patch('sys.argv', ['repeat_transit.py']), patch('subprocess.run') as run:
            run.return_value.returncode = 1
            with self.assertRaises(SystemExit):
                runner['main']()
            run.assert_called_once()
            self.assertNotIn('--nvidia', run.call_args.args[0])
