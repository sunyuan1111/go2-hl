"""Run finite, isolated Go2 simulations. No hardware commands."""
from terrain import scene
from evaluate import params
from concurrent.futures import ThreadPoolExecutor
import random,subprocess,math,sys,json,tempfile
from pathlib import Path
import xml.etree.ElementTree as ET

def scenario(kind,seed=0):
    r=random.Random(seed)
    x=r.uniform(2.1,2.7)
    y=r.uniform(-.16,.16)
    w=r.uniform(.36,.76)
    boxes=[]
    if kind=='box':boxes=[[x,y,.44,w,.58]]
    elif kind=='pole':boxes=[[x,y,.055,.055,.86]]
    elif kind=='low':boxes=[[x,y,.36,w,r.uniform(.08,.17)]]
    elif kind=='wall':boxes=[[x,y,.2,4,1.1]]
    elif kind=='gap':boxes=[[x,.96,.6,.50,.8],[x,-.96,.6,.50,.8]]
    elif kind=='clutter':boxes=[[x,y,.45,.40,.7],[x+.1,.93 if seed%2 else -.93,.68,.6,.8]]
    elif kind=='slalom':
        boxes=[[x-.25,y,.38,.43,.72],[x+1.35,(-.84 if y>0 else .84),.44,.53,.65]]
    elif kind=='wire':boxes=[[x,y,.012,1.1,.008]]
    elif kind=='cable':boxes=[[x,y,.04,1,.022]]
    elif kind not in ['clear','loss','manual']:raise ValueError(kind)
    return dict(kind=kind,seed=seed,boxes=boxes,delay=r.randrange(7),loss=r.uniform(.01,.18),
                manual=r.uniform(1.4,8.5) if kind=='manual' else 12,
                blind=r.uniform(1.4,7.5) if kind=='loss' else 12,mu=r.uniform(.60,1.1))
def trial(case,modes,log=None):
    model=ET.fromstring(scene([[-7,16,0,0]]))
    model.find("worldbody/geom[@name='slab0']").set("group","5")
    for x,y,a,b,h in case['boxes']:
        ET.SubElement(model.find('worldbody'),'geom',type='box',group='4',size=f'{a/2} {b/2} {h/2}',pos=f'{x} {y} {h/2}')
    commands=''
    for mode in modes:
        env=[case['seed'],mode,case['delay'],case['loss'],case['manual'],case['blind'],case['mu']]
        commands+=' '.join(map(str,params('reflex')+env))+'\n'
    with tempfile.TemporaryDirectory() as folder:
        path=Path(folder)/'scene.xml'
        path.write_bytes(ET.tostring(model))
        args=['out/arena',str(path)]+([str(log)] if log else [])
        proc=subprocess.run(args,input=commands,text=True,capture_output=True,check=True,timeout=12)
    rows=[list(map(float,s.split())) for s in proc.stdout.splitlines()]
    assert len(rows)==len(modes) and all(len(v)==9 and all(map(math.isfinite,v)) for v in rows)
    return rows
def passed(c,a):
    x,y,tilt,lat,hit,state,halt,drift,speed=a
    if hit or tilt>35 or speed>.1 or drift>.22:return False
    if c['manual']<10 and c['manual']<c['blind']:return state==6
    if c['kind']=='loss':return state==5 and halt-c['blind']<=.26
    if c['kind']=='wall':return state==4 and x+.35<c['boxes'][0][0]-.1
    finish=max([3.5]+[b[0]+b[2]/2+.34 for b in c['boxes']])
    return state==7 and x>=finish and lat<1.65
kinds=['clear','box','pole','low','wall','gap','clutter','loss','manual','cable','slalom','wire']
def batch(seed,n):
    cases=[scenario(k,seed+i) for k in kinds for i in range(n)]
    with ThreadPoolExecutor(10) as pool:
        for c,results in zip(cases,pool.map(lambda case:trial(case,[0,1]),cases)):
            c['results']=results
    for k in kinds:
        group=[c for c in cases if c['kind']==k]
        print(k,[(sum(passed(c,c['results'][v]) for c in group),sum(int(c['results'][v][4]) for c in group)) for v in [0,1]],flush=True)
    return cases
if __name__=='__main__':
    data=batch(int(sys.argv[1]),int(sys.argv[2]))
    Path(sys.argv[3]).write_text(json.dumps(data))
