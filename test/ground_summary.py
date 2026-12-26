"""Summarize the exact trial set, including failures and missing evidence."""
import csv
import os
from pathlib import Path
import re
import statistics
import sys

EXPECT = {'box': 4, 'late_box': 4, 'retreat': 4, 'stale_scan': 4, 'stale_pose': 4,
          'blind': 6, 'rear_block': 6, 'cancel': 5}
ROOT = Path(sys.argv[1])
N = int(sys.argv[2])
RESULT = re.compile(r'^Nav2 result=(\d+), case=(\w+), trial=(\d+), '
                    r'final=([-\d.]+),([-\d.]+), error=([\d.]+), plans=(\d+), '
                    r'max lateral distance=([\d.]+), minimum axis gap=([-\d.]+),', re.M)


def trial(scene, i):
    matches = list(ROOT.rglob(f'{scene}-{i}.log'))
    if len(matches) != 1:
        return ['missing' if not matches else 'duplicate'] + [''] * 8
    log = matches[0].read_text(errors='replace')
    hits = RESULT.findall(log)
    if len(hits) != 1 or hits[0][1:3] != (scene, str(i)):
        detail = next((s for s in reversed(log.splitlines())
                       if 'Error:' in s or 'AssertionError' in s), 'no final measurement')
        return ['failed'] + [''] * 7 + [detail[:300]]
    status, _, _, x, y, error, plans, lateral, gap = hits[0]
    ok = (int(status) == EXPECT[scene] and 'GROUND_TRIAL_PASSED' in log and
          (int(status) != 4 or float(error) <= .1) and float(gap) >= 0)
    return ['pass' if ok else 'failed', status, x, y, error if status == '4' else '',
            plans, lateral, gap, '' if ok else 'see log']


failed = False
with open(os.environ['GITHUB_STEP_SUMMARY'], 'a') as report, open('results.csv', 'w', newline='') as stream:
    writer = csv.writer(stream)
    writer.writerow(['scenario', 'trial', 'result', 'status', 'x_m', 'y_m', 'goal_error_m',
                     'plans', 'max_abs_y_m', 'min_axis_gap_m', 'detail'])
    print('## SC-09 · ROS 2 Humble\n', file=report)
    print('|Scenario|Passed|Mean / max error in successful arrivals|Min axis gap|Failed trial IDs|',
          file=report)
    print('|---|---:|---:|---:|---|', file=report)
    for scene in EXPECT:
        errors, gaps, bad, compact = [], [], [], []
        for i in range(N):
            row = trial(scene, i)
            writer.writerow([scene, i] + row)
            if row[0] != 'pass':
                failed = True
                bad.append(str(i))
                compact.append(row[0])
                continue
            gaps.append(float(row[7]))
            if row[4]:
                errors.append(float(row[4]))
            compact.append((row[4] or '-') + '/' + row[7])
        err = (f'{100*statistics.mean(errors):.2f}/{100*max(errors):.2f} cm'
               if errors else 'n/a')
        gap = f'{100*min(gaps):.2f} cm' if gaps else 'n/a'
        print(f'|{scene}|{N-len(bad)}/{N}|{err}|{gap}|{", ".join(bad) or "none"}|', file=report)
        print(f'::notice::SC09 {scene} {N-len(bad)}/{N}, mean/max {err}, gap {gap}, '
              f'trial error/gap m: {" ".join(compact)}')
if failed:
    sys.exit('At least one trial failed or is missing.')
