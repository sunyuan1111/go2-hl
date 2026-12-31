"""Turn poses into an array of 50 Hz body transforms for the LAN viewer."""
import tempfile
import subprocess
import numpy as np
import mujoco as mj
from evaluate import params
from research import line,ok
def simulate(model,policy,env):
    with tempfile.TemporaryDirectory(prefix='go2-hl-') as tmp:
        fn=tmp+'/frames.txt'
        run=subprocess.run(['./sim',fn],input=line(params(policy),env),text=True,
                           capture_output=True,check=True,timeout=6)
        metrics=list(map(float,run.stdout.split()))
        data=np.loadtxt(fn)
    return dict(policy=policy,env=env,metrics=metrics,ok=ok(metrics)),pack(model,data)

def pack(model,data):
    d=mj.MjData(model)
    frames=np.empty((len(data),4+7*model.nbody),dtype='<f4')
    assert len(data) in (375,550)
    for i,row in enumerate(data):
        d.qpos[:]=row[4:]
        mj.mj_forward(model,d)
        frames[i]=np.concatenate((row[:4],d.xpos.reshape(-1),d.xquat.reshape(-1)))
    return frames.tobytes()
