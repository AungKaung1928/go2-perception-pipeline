#!/usr/bin/env python3
"""The README numbers must match runs/ and the code. Standard library only: python3 test/test_readme_numbers.py"""
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'scripts'))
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
    assert len({len(v) for v in f.values() if isinstance(v, list)}) == 1, 'columns of different length: zip would drop rows'
    for row in zip(f['pitch_deg'], f['raw'], f['kept'], f['floor_kept'], f['floor'],
                   f['level_kept'], f['level_floor_kept']):
        must('| {} deg | {:,} | {:,} | {:,} of {:,} | {:,} | {:,} |'.format(*row))
    assert f"at most {max(r - g for r, g in zip(f['raw'], f['floor'])):,} points are not floor" in README


def test_world_shapes_match_gazebo():
    """The sizes the model reads from the world file, against what Gazebo's sensor measured in the same world."""
    from world_raycast import shapes
    world, gazebo = shapes(), CLAIMS['gazebo_check']
    assert len(world) == 7
    _, (radius,), centre = world['unit_sphere']
    fit = gazebo['sphere_fit']
    assert abs(radius - fit['radius']) < 0.01 and math.dist(centre, fit['centre']) < 0.01, (radius, centre)
    _, half, pos = world['wall_2']
    assert abs(pos[0] + half[0] - gazebo['wall_2_face_x']) < 0.01, (pos, half)


def test_pitch_table_matches_gazebo():
    model, gazebo = CLAIMS['floor_after_cut'], CLAIMS['gazebo_check']
    assert model['pitch_deg'] == gazebo['pitch_deg'] and model['raw'] == gazebo['raw']
    must(f"({gazebo['raw'][0]:,} at 0 deg)")
    must('keeps {:,}, {:,}, {:,} and {:,} points'.format(*gazebo['kept']))
    worst = max(abs(a - b) for k in ('kept', 'level_kept') for a, b in zip(model[k], gazebo[k]))
    must(f'at most {worst} away from the model')


def test_filter_limits():
    code = (ROOT / 'src/ground_filter_node.cpp').read_text()
    low, high = re.search(r'setFilterLimits\((-?[\d.]+), ([\d.]+)\)', code).groups()
    must(f'keeps {low} m <= z <= {high} m', 2)
    must(f"The node's cut ({low} m) is for the Go2 mount")
    must(f'so {low} m means the same as before')
    test = (ROOT / 'test/test_launch_filter.py').read_text()
    kept, dropped = (len(re.search(rf'{n}_Z = \[(.*)\]', test)[1].split(',')) for n in ('KEPT', 'DROPPED'))
    must(f'({kept + dropped + 1} sent: {kept} inside, {dropped} outside, 1 NaN; only the {kept} inside return)')
    must(f'The NaN point has no height, so the figure shows {kept + dropped}.')


def test_kitti_settings():
    """Scan count, mount height, band, RANSAC settings and the timing conditions, from runs/kitti6_r1.json and the bench code."""
    k = json.loads((ROOT / 'runs/kitti6_r1.json').read_text())
    n = len(SCANS)
    for text in (f'On {n} neighbouring KITTI scans', f'run outside ROS on {n} recorded scans', f'the {n} KITTI Velodyne HDL-64E scans',
                 f'| Per scan ({n} scans) |'):
        must(text)
    mean_k = round(sum(s['points'] for s in SCANS) / n / 1000)
    assert all(abs(s['points'] / 1000 - mean_k) < 1 for s in SCANS)
    must(f'(about {mean_k}k points each')
    band, r = k['margin_m'], k['ransac']
    assert abs(k['passthrough']['z_min'] - (band - k['sensor_height_m'])) < 1e-9 and r['distance_m'] == band
    must(f"ground at -{k['sensor_height_m']} m")
    must(f"below z = {k['passthrough']['z_min']} m ({band} m band)")
    must(f"RANSAC uses the same {r['distance_m']} m as its inlier distance, at most {r['max_iterations']} iterations")
    bench = (ROOT / 'bench/ransac_iterations.cpp').read_text() + (ROOT / 'bench/ground_split.cpp').read_text()
    conf = re.search(r'setProbability\((0\.\d+)\)', bench)[1]
    seed = re.search(r'seeds its RNG with (\d+)', bench)[1]
    assert f"setMaxIterations({r['max_iterations']})" in bench
    must(f'(PCL stops early at {100 * float(conf):.0f} % confidence, here after')
    must(f"PCL's fixed seed ({seed})")
    threads, runs = re.search(r'(\d+) thread, median of (\d+) runs', k['timing']).groups()
    must(f'{threads} thread, median of {runs} |')
    # The timed call returns one label per point, so the run file, the code that writes it and the README say so.
    what = k['timing'].split(' (')[0]
    assert 'std::vector<Label> passthrough_split' in bench and f'"timing\\": \\"{what} (' in (ROOT / 'bench/ground_bench.cpp').read_text()
    must(f'| Time, {what}, {threads} thread, median of {runs} |')
    both = [s['ground_both'] / (s['passthrough']['ground'] + s['ransac']['ground'] - s['ground_both']) for s in SCANS]
    must(f'disagree on about 1 in {round(1 / (1 - sum(both) / n))} ground points')
    tilts = [math.degrees(math.atan2(math.hypot(a, b), c)) for a, b, c, _ in (s['ransac']['plane_abcd'] for s in SCANS)]
    rise = 20 * math.tan(math.radians(1.8))
    assert min(tilts) <= 1.8 <= max(tilts) and round(rise / band) == 3
    must(f'(1.8 deg is {rise:.2f} m of height at 20 m, three times the band)')
    steps, iters = CLAIMS['scan_motion_m']['steps'], CLAIMS['ransac_iterations']['per_scan']
    must(f'apart, about {sum(steps):.1f} m in total, so this is one place')
    assert f'- 2026-12-24: the {n} KITTI scans are neighbours on one stretch of road' in README
    assert f"- 2026-12-24: RANSAC ran {min(iters)}-{max(iters)} iterations per scan, not {r['max_iterations']}; {r['max_iterations']} is the limit." in README
    assert f'- 2026-12-24: plane tilt is {min(tilts):.1f}-{max(tilts):.1f} deg, not ' in README
    pcl = re.search(r'PCL (\d+\.\d+)', CLAIMS['ransac_iterations']['from'])[1]
    must(f'- PCL {pcl}\n')
    must(f'(needs PCL {pcl} dev headers and CMake, no ROS)')


def test_level_frame_sentences():
    """The tf wait in the node and the counts of test/test_launch_level.py, recomputed from that file's own constants."""
    code = (ROOT / 'src/ground_filter_node.cpp').read_text()
    wait_s = float(re.search(r'Duration::from_seconds\(([\d.]+)\)', code)[1])
    must(f"looked up at the cloud's timestamp, waiting up to {1000 * wait_s:.0f} ms")
    src = (ROOT / 'test/test_launch_level.py').read_text()
    ns = {'math': math}
    exec('\n'.join(l for l in src.split('\n') if re.match(r'(PITCH, HEIGHT|FLOOR|OBSTACLES) = ', l)), ns)
    exec(src[src.index('def in_sensor'):src.index('KEPT_LEVEL')], ns)
    n_floor, n_obst = len(ns['FLOOR']), len(ns['OBSTACLES'])
    kept = ns['KEPT_PLAIN']
    floor_kept = sum(i < n_floor for i in kept)
    lost = n_obst - sum(i >= n_floor for i in kept)
    must(f"pitches the sensor {math.degrees(ns['PITCH']):.0f} deg with tf and checks four cases: no parameter "
         f"({floor_kept} floor points kept, {lost} low obstacle lost), `level_frame` (exactly the {n_obst} obstacles)")


if __name__ == '__main__':
    for name, check in list(globals().items()):
        if name.startswith('test_'):
            check()
            print('ok', name)
