"""Export visual meshes and MuJoCo kinematics for a read-only 3D replay."""
from evaluate import *
from replay import simulate
import mujoco as mj
import numpy as np
out=Path('web/data')
out.mkdir(exist_ok=True,parents=True)
m=mj.MjModel.from_xml_path('model/scene_flat.xml')
d=mj.MjData(m)
def span(adr,n,i):
    return slice(adr[i],adr[i]+n[i])
def arr(a):
    return a.astype(float).round(7).tolist()
meshes=[]
with (out/'model.bin').open('wb') as f:
    for i in range(m.nmesh):
        v=m.mesh_vert[span(m.mesh_vertadr,m.mesh_vertnum,i)]
        faces=m.mesh_face[span(m.mesh_faceadr,m.mesh_facenum,i)]
        meshes.append([len(v),len(faces)])
        v.astype('<f4').tofile(f);faces.astype('<u4').tofile(f)
geoms=[]
for i in np.nonzero(m.geom_group==2)[0]:
    geoms.append([int(m.geom_bodyid[i]),int(m.geom_dataid[i]),int(m.geom_matid[i]),arr(m.geom_pos[i]),arr(m.geom_quat[i]),arr(m.geom_size[i])])
meta=dict(meshes=meshes,geoms=geoms,nbody=m.nbody,dt=.02,clips={},search={})
for name in ('flat','robust','reflex'):
    steps=[]
    path=Path('out/'+name+'.jsonl')
    if not path.exists():path=Path('records')/path.name
    for l in path.open():
        it=json.loads(l)
        top=it['results'][it['rank'][0]]
        steps.append([fitness(top),sum(map(ok,top)),len(top),len(it['pop'])])
    meta['search'][name]=steps
report=json.load(open('out/report.json'))
meta.update(git=report['git'],tests={k:v['summary'] for k,v in report['tests'].items()})
def record(label,policy,env):
    meta['clips'][label],frames=simulate(m,policy,env)
    (out/(label+'.bin')).write_bytes(frames)
record('walk','reflex',FLAT)
record('first','initial',FLAT)
env=report['tests']['side']['conditions'][0]
record('push','reflex',env)
record('fall','flat',env)
record('random','reflex',report['tests']['random']['conditions'][0])
limits=json.load(open('out/limits.json'))
meta['limits']=limits['summary']
for i,a in enumerate(limits['results']):
    if a[2]>60:
        record('miss','reflex',limits['conditions'][i])
        break
save(out/'index.json',meta)
