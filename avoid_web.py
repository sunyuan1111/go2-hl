"""Deterministic command-and-replay for the isolated obstacle simulator."""
import json,tempfile
from pathlib import Path
from functools import lru_cache
from urllib.parse import parse_qs
import numpy as np
from avoid import kinds,passed,trial
from replay import pack

@lru_cache(1)
def archive():
    return json.loads(Path('records/avoid/avoid-test.json').read_text())

def summary():
    return {k:[[sum(passed(c,c['results'][v]) for c in archive() if c['kind']==k),
                sum(int(c['results'][v][4]) for c in archive() if c['kind']==k)] for v in (0,1)] for k in kinds}

def arguments(query):
    q=parse_qs(query,max_num_fields=4,strict_parsing=True)
    i,steer,stop=[int(q[k][0]) for k in ('i','steer','stop')]
    if not 0<=i<len(archive()) or steer not in (0,1) or not -1<=stop<=549:
        raise ValueError()
    return i,steer,stop

@lru_cache(20)
def simulate(model,i,steer,stop):
    c=archive()[i].copy()
    if stop>=0:c['manual']=min(c['manual'],stop*.02)
    with tempfile.TemporaryDirectory() as tmp:
        f=Path(tmp)/'frames'
        a=trial(c,[steer],f)[0]
        poses=pack(model,np.loadtxt(f))
        scans=np.full((110,214),np.nan,dtype='<f4')
        for row in Path(str(f)+'.scan').read_text().splitlines():
            vals=np.fromstring(row,sep=' ')
            scans[int(vals[0]),:len(vals)-1]=vals[1:]
    if stop<0 and not np.allclose(a,c['results'][steer],atol=1e-6):
        raise ValueError('record mismatch')
    return dict(boxes=c['boxes'],ok=passed(c,a),metrics=a,kind=c['kind']),poses+scans.tobytes()
