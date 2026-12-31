"""Serve measured trials only. The browser supplies an index and a controller."""
from pathlib import Path
import json, tempfile
import numpy as np
from functools import lru_cache
from urllib.parse import parse_qs
from terrain import trial,verdict
from terrain_stats import stats
from replay import pack

@lru_cache(1)
def report():
    return json.loads(Path('records/terrain/held.json').read_text())

def listing():
    doc=report()
    return dict(commit=doc['commit'],stats=stats(doc),
                cases=[dict(kind=c['kind'],value=c['value'],
                            passed={v:verdict(c,a) for v,a in c['results'].items()})
                       for c in doc['rows']])

def arguments(query):
    args=parse_qs(query,max_num_fields=2,strict_parsing=True)
    i=int(args['i'][0])
    version=int(args['v'][0])
    if not 0<=i<len(report()['rows']) or version not in [0,1,4,5]:
        raise ValueError('trial not found')
    return i,version

@lru_cache(32)
def simulate(model,i,version):
    c=report()['rows'][i]
    with tempfile.TemporaryDirectory() as tmp:
        log=Path(tmp)/'frames.txt'
        a=trial(c,[version],log)[0]
        data=np.loadtxt(log)
    if verdict(c,a)!=verdict(c,c['results'][str(version)]):
        raise RuntimeError('recorded result differs from replay')
    return dict(env=c['env'],spans=c['spans'],ok=verdict(c,a),metrics=a),pack(model,data)
