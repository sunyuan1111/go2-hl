"""Read archived data only. No ROS imports, networking, or device I/O."""
from pathlib import Path
import argparse
import hashlib
import json
import math

ROOT = Path('records/real')
PARAMS = json.loads(Path('configs/reflex.json').read_text())


def commanded_x(q):
    # Invert the thigh/knee IK in policy.hpp. Hardware order FR FL RR RL.
    return [-.426 * math.cos(q[i+2]/2) * math.sin(q[i+1]+q[i+2]/2)
            for i in range(0, 12, 3)]


def signature(walk, last_settle):
    hz, duty, _, _, reach, trim = PARAMS[:6]
    observed = []
    for row in walk:
        fr, fl, rr, rl = commanded_x(row['q_cmd'])
        observed.append((row['t'], row['drive'], (fl+rr)/2, (fr+rl)/2))

    def rms(start, freq):
        err = 0.
        for t, drive, a, b in observed:
            for shift, x in ((0., a), (.5, b)):
                u = ((t - start)*freq + shift) % 1.
                shape = (1-2*u/duty if u < duty else
                         -math.cos(math.pi*(u-duty)/(1-duty)))
                err += (x - trim - drive*reach*shape)**2
        return 1000*math.sqrt(err/(2*len(observed)))

    # Phase transitions are between adjacent 100 Hz samples. Only fit that
    # sub-sample time offset, using the same search for the baseline frequency.
    starts = [last_settle + (walk[0]['t']-last_settle)*i/100 for i in range(101)]
    return {str(freq): round(min(rms(t, freq) for t in starts), 4)
            for freq in (hz, 2.3)}


def audit(path):
    data = path.read_bytes()
    rows = [json.loads(s) for s in data.splitlines()]
    if not all(b['t'] > a['t'] for a, b in zip(rows, rows[1:])):
        raise ValueError(f'nonmonotonic timestamps in {path}')
    report = dict(file=path.name, sha256=hashlib.sha256(data).hexdigest(), rows=len(rows))
    walk = [r for r in rows if r['phase'] in ('WALK', 'AVOID_WALK')]
    report['walk_samples'] = len(walk)
    if walk:
        report['walk_span_s'] = round(walk[-1]['t'] - walk[0]['t'], 4)
        for i, key in enumerate(('roll', 'pitch')):
            report[key+'_abs_max_deg'] = round(math.degrees(max(abs(r['rpy'][i]) for r in walk)), 3)
        report['yaw_delta_deg'] = round(math.degrees(math.remainder(
            walk[-1]['rpy'][2] - walk[0]['rpy'][2], 2*math.pi)), 3)
        last = max(r['t'] for r in rows if r['phase'] == 'SETTLE')
        report['diagonal_rms_mm_by_hz'] = signature(walk, last)
        if 'nav_state' in walk[0]:
            blocked = next((r for r in walk if r['nav_state']=='Blocked'), None)
            if blocked:
                report['first_blocked'] = {k:blocked[k] for k in ('t','nearest','drive')}
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    result = [audit(p) for p in sorted(ROOT.glob('*.jsonl'))]
    print(json.dumps(result, indent=2))
    if args.check and result != json.loads((ROOT/'audit.json').read_text()):
        raise SystemExit('Archived telemetry or derived metrics changed')


if __name__ == '__main__':
    main()
