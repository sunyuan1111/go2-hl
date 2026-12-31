"""Regression checks for the frozen experiment and the same-scene viewer."""
import json
import numpy as np
import mujoco as mj
import courses
from terrain import scene,suite,verdict,setup,trial
from freeze import choose
from pathlib import Path

def check():
    doc=courses.report()
    winner=choose('records/terrain/round1.json')
    assert f'selectedVersion={winner};' in Path('selected.hpp').read_text()
    expected=suite('test')
    assert len(doc['rows'])==len(expected)==540
    for c,original in zip(doc['rows'],expected):
        assert {k:c[k] for k in original}==original
    # Dropping only the visual geoms must leave inertial parameters unchanged.
    flat=mj.MjModel.from_xml_path('model/scene_flat.xml')
    stripped=mj.MjModel.from_xml_string(scene(setup('up',15)['spans']).decode())
    for attr in ['body_mass','body_inertia','dof_damping','dof_armature','actuator_trnid']:
        np.testing.assert_allclose(getattr(flat,attr),getattr(stripped,attr))
    for i in [0,65,120,180,200,280,300,365,430,521]:
        c=doc['rows'][i]
        a,b=trial(c,[5,winner])
        assert a==b
        np.testing.assert_allclose(a,c['results']['5'],rtol=1e-6,atol=1e-7)
        for v in (0,5):
            meta,data=courses.simulate(flat,i,v)
            assert len(data)==375*(4+7*flat.nbody)*4
            assert meta['ok']==verdict(c,c['results'][str(v)])
    print('Verified frozen courses, inertia, selected controller, replay and failure labels.')
if __name__=='__main__':check()
