#!/usr/bin/env python3
"""The README numbers must match runs/ and the code. Standard library only: python3 test/test_readme_numbers.py"""
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
README = (ROOT / 'README.md').read_text()
SCANS = json.loads((ROOT / 'runs/kitti6_r1.json').read_text())['scans']
CLAIMS = json.loads((ROOT / 'runs/claims_2026-12-24.json').read_text())
BODY = README.split('## Corrections')[0]  # the corrections quote old numbers


def span(values, fmt):
    return f'{fmt % min(values)}-{fmt % max(values)}'


def must(text, times=1):
    assert BODY.count(text) == times, f'README has {BODY.count(text)}x {text!r}, expected {times}x'


def test_kitti():
    share = {m: [100 * s[m]['ground'] / s['points'] for s in SCANS] for m in ('passthrough', 'ransac')}
    must(f"| Called ground | {span(share['passthrough'], '%.1f')} % | {span(share['ransac'], '%.1f')} % |")
    must(f"{span(share['passthrough'] + share['ransac'], '%.0f')} % of points ground")
    ms = [span([s[m]['ms'] for s in SCANS], f) for m, f in (('passthrough', '%.2f'), ('ransac', '%.0f'))]
    must(f'median of 7 | {ms[0]} ms | {ms[1]} ms |')
    must(f'RANSAC costs {ms[1]} ms per scan vs {ms[0]} ms')
    both = [s['ground_both'] / (s['passthrough']['ground'] + s['ransac']['ground'] - s['ground_both']) for s in SCANS]
    must(span(both, '%.2f'), 2)
    planes = [s['ransac']['plane_abcd'] for s in SCANS]
    must(f"{span([d / c for _, _, c, d in planes], '%.2f')} m below the sensor")
    must(f"tilted {span([math.degrees(math.atan2(math.hypot(a, b), c)) for a, b, c, _ in planes], '%.1f')} deg")


def test_claims_file():
    must(f"here after {span(CLAIMS['ransac_iterations']['per_scan'], '%d')})")
    steps = CLAIMS['scan_motion_m']['steps']
    must(f"{span(steps, '%.2f')} m apart, about {sum(steps):.1f} m in total")
    f = CLAIMS['floor_after_cut']
    for row in zip(f['pitch_deg'], f['raw'], f['kept'], f['floor_kept'], f['floor'],
                   f['level_kept'], f['level_floor_kept']):
        must('| {} deg | {:,} | {:,} | {:,} of {:,} | {:,} | {:,} |'.format(*row))
    assert f"at most {max(r - g for r, g in zip(f['raw'], f['floor'])):,} points are not floor" in README


def test_filter_limits():
    code = (ROOT / 'src/ground_filter_node.cpp').read_text()
    low, high = re.search(r'setFilterLimits\((-?[\d.]+), ([\d.]+)\)', code).groups()
    must(f'keeps {low} m <= z <= {high} m', 2)
    test = (ROOT / 'test/test_launch_filter.py').read_text()
    kept, dropped = (len(re.search(rf'{n}_Z = \[(.*)\]', test)[1].split(',')) for n in ('KEPT', 'DROPPED'))
    must(f'({kept + dropped + 1} sent: {kept} inside, {dropped} outside, 1 NaN; only the {kept} inside return)')


if __name__ == '__main__':
    for name, check in list(globals().items()):
        if name.startswith('test_'):
            check()
            print('ok', name)
