import json
from pathlib import Path
import runpy
import tempfile
import unittest


demo = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'scripts' / 'overlap_demo.py'))


class OverlapDemoTest(unittest.TestCase):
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
