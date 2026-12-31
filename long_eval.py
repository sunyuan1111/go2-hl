"""CPU-only regression suite for the published AvoidLong controller."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import random
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from avoid import passed, scenario
from evaluate import params
from terrain import scene

LONG = ('corridor_3box', 'slalom_5box', 'corridor_deadend')
KINDS = LONG + ('clear', 'box', 'pole', 'low', 'gap', 'clutter', 'loss', 'manual')
FIELDS = ('x', 'y', 'tilt_deg', 'lateral', 'contact', 'status', 'halt_s', 'overshoot', 'speed')
SEEDS = range(813701, 813721)


def make_case(kind, seed):
    if kind not in LONG:
        return dict(scenario(kind, seed), deadline=10)
    rng = random.Random(seed)
    case = scenario('clear', seed)
    boxes = [[5, side * 1.55, 16, .10, 1.1] for side in (-1, 1)]
    if kind == 'corridor_deadend':
        boxes.append([7, 0, .20, 3, 1.1])
    else:
        n = 3 if kind == 'corridor_3box' else 5
        side = rng.choice([-1, 1])
        for i in range(n):
            x = 2 + 6 * i / (n - 1) + rng.uniform(-.15, .15)
            y = (rng.uniform(-.75, .75) if n == 3
                 else side * (-1)**i * rng.uniform(.30, .55))
            boxes.append([x, y, .42, rng.uniform(.38, .56), .65])
    return dict(case, kind=kind, boxes=boxes, manual=30, blind=30, deadline=21)


def success(case, a):
    if case['kind'] not in LONG:
        return passed(case, a)
    x, y, tilt, lateral, contact, status, halt, overshoot, speed = a
    if contact or tilt > 35 or speed > .1 or overshoot > .22:
        return False
    if case['kind'] == 'corridor_deadend':
        return status == 4 and 5 <= x < 6.55
    finish = max(x0 + width / 2 + .34 for x0, _, width, _, _ in case['boxes'][2:])
    return status == 7 and x >= finish


def run(case):
    model = ET.fromstring(scene([[-7, 18, 0, 0]]))
    world = model.find('worldbody')
    world.find("geom[@name='slab0']").set('group', '5')
    for x, y, w, d, h in case['boxes']:
        ET.SubElement(world, 'geom', type='box', group='4',
                      size=f'{w/2} {d/2} {h/2}', pos=f'{x} {y} {h/2}')
    env = [case['seed'], 1, case['delay'], case['loss'], case['manual'],
           case['blind'], case['mu'], case['deadline']]
    with TemporaryDirectory() as tmp:
        xml = Path(tmp) / 'scene.xml'
        xml.write_bytes(ET.tostring(model))
        row = ' '.join(map(str, params('reflex') + env))
        out = subprocess.check_output(['out/arena_long', xml], text=True,
                                      input=row + '\n', timeout=90)
    a = list(map(float, out.split()))
    if len(a) != len(FIELDS) or not all(map(math.isfinite, a)):
        raise ValueError(out)
    return dict(case=case, result=dict(zip(FIELDS, a)), passed=success(case, a))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--workers', type=int, default=6)
    args = parser.parse_args()
    cases = [make_case(k, s) for k in KINDS for s in SEEDS]
    with ThreadPoolExecutor(args.workers) as pool:
        rows = list(pool.map(run, cases))
    Path('out/long.json').write_text(json.dumps(rows, indent=2) + '\n')
    for k in KINDS:
        group = [r for r in rows if r['case']['kind'] == k]
        print(k, sum(r['passed'] for r in group), '/', len(group),
              'contacts', sum(int(r['result']['contact']) for r in group),
              'mean x', round(sum(r['result']['x'] for r in group)/len(group), 3),
              'peak tilt', round(max(r['result']['tilt_deg'] for r in group), 2))
    if args.check:
        import numpy as np
        saved = json.loads(Path('records/long.json').read_text())
        for a, b in zip(rows, saved, strict=True):
            if (a['case'], a['passed']) != (b['case'], b['passed']):
                raise ValueError((a, b))
            np.testing.assert_allclose([a['result'][f] for f in FIELDS],
                                       [b['result'][f] for f in FIELDS],
                                       rtol=1e-6, atol=1e-7)


if __name__ == '__main__':
    main()
