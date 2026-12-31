"""Local CPU regression checks. Never contacts the robot."""
import json
from research import *
from evaluate import params
from replay import simulate,mj
from serve import arguments
model=mj.MjModel.from_xml_path('model/scene_flat.xml')
env=[.65,0,160,3,3,0,0]
with ThreadPoolExecutor(3) as pool:
    first,flat,final=evaluate(pool,[BASE,params('flat'),params('reflex')],[FLAT,env])
    assert not ok(first[0]) and abs(first[0][0]-.7634)<.01
    assert ok(flat[0]) and not ok(flat[1]) and flat[1][2]>60
    assert all(map(ok,final)) and abs(final[0][0]-2.730)<.01
meta,b=simulate(model,'reflex',env)
assert meta['metrics']==final[1] and len(b)==375*(4+7*model.nbody)*4
for bad in ['force=20','policy=reflex&force=nan&time=3&mu=1&angle=90&delay=0',
            'policy=reflex&force=1000&time=3&mu=1&angle=90&delay=0']:
    try: arguments(bad)
    except (KeyError,ValueError):pass
    else:raise AssertionError('out-of-range trial accepted')
print('OK: baseline, falling control, recovery, frame export, API bounds')
