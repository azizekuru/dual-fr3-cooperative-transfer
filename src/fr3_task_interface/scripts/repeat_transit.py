"""Repeat the same three-object Gazebo profile in separate sessions."""
import argparse
import csv
import json
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile


OPTIONS = """
--gui --trio --speed-stage1 --carry-scale-10 --reduce-shelf-timing-points
--verify fast --direct-prism --direct-cylinder --direct-cube --paired-direct
--reuse-pregrasp --adaptive-gate --lighter-idle --table-align-080
--faster-grasp-entry --faster-shelf-exit --faster-empty-retreat --faster-pick-lift
--prewarm-release-gate --compact-routes --reduce-align-timing --reduce-wrist-timing
--adaptive-cross-timing --omit-idle-contacts --two-step-seating --adaptive-fingers
--reduce-turn-timing --preview-transit
""".split()


def result(folder, code):
    path = folder / 'summary.json'
    data = json.loads(path.read_text()) if path.exists() else {}
    previews = data.get('transit_previews', {})
    tasks = [previews.get(str(i), {}) for i in range(3)]
    verified = sum(len({2, 4, 5}.intersection(t.get('checked', []))) for t in tasks)
    wait = sum(t['wait_s'] for t in tasks) if all('wait_s' in t for t in tasks) else None
    counts = data.get('event_counts', {})
    paired = counts.get('paired_segments', 0)
    recheck = data.get('stage_totals_s', {}).get('right_route_recheck')
    total = recheck + wait if wait is not None and recheck is not None else None
    passed = (code == 0 and data.get('result') == 'succeeded' and
              data.get('transitions_verified') is True and paired == 16)
    complete = (passed and verified == 9 and counts.get('right_route_recheck') == 3
                and total is not None and all(not t.get('replan') and 'fallback' not in t for t in tasks))
    return dict(folder=str(folder), exit_code=code, passed=passed, preview_complete=complete,
                checked=verified, paired=paired, wait_s=wait, recheck_with_wait_s=total,
                wall_s=data.get('wall_s'), rtf=data.get('rtf'), idle_s=data.get('idle_s'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeat', type=int, default=2)
    parser.add_argument('--nvidia', action='store_true')
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('--repeat en az 1 olmalı')
    log = Path('log').resolve()
    log.mkdir(exist_ok=True)
    batch = Path(tempfile.mkdtemp(dir=log, prefix='transit_batch_'))
    report = batch / 'results.csv'
    print(f'Sonuçlar — {report}', flush=True)
    command = [sys.executable, str(Path(__file__).with_name('profile_pair.py')), *OPTIONS]
    if args.nvidia:
        command.append('--nvidia')
    rows = []
    with report.open('x', newline='') as stream:
        for i in range(1, args.repeat+1):
            # Keep the same parent as profile_pair so the seed cache stays in log/.
            folder = log / f'pair_profile_{batch.name}_{i}'
            print(f'[{i}/{args.repeat}] Prizma → silindir → küp', flush=True)
            code = subprocess.run([*command, '--output-dir', str(folder)]).returncode
            row = result(folder, code)
            rows.append(row)
            if i == 1:
                writer = csv.DictWriter(stream, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            stream.flush()
            if not row['passed']:
                raise SystemExit(f'Aktarım veya ölçüm başarısız. Seri durdu. Kayıt — {folder}')
    print(f"Aktarım {len(rows)}/{args.repeat} | Tam ön plan {sum(r['preview_complete'] for r in rows)}/{args.repeat}")
    for key, label in [('wall_s', 'Görev'), ('recheck_with_wait_s', 'Bekleme dahil raf kontrolü')]:
        values = [r[key] for r in rows if r[key] is not None]
        if values:
            print(f'{label} ortalaması — {statistics.mean(values):.2f} s ({len(values)} ölçüm)')
    print(f'Sonuçlar — {report}')


if __name__ == '__main__':
    main()
