"""Matched course trials. Geometry is external to the toe/IMU controller."""
from concurrent.futures import ThreadPoolExecutor
import json, math, os, random, statistics, subprocess, sys, tempfile
from pathlib import Path
import xml.etree.ElementTree as ET
from evaluate import params
from research import line, ok, save, FLAT

def surface(kind,value,start=.56,width=.30):
    """Top edges (x0,x1,z0,z1), including lead-in and landing."""
    if kind in ('flat','flatPush'):return [[-6,10,0.,0.]]
    spans=[[-6,start,0.,0.]]
    x,z=start,0
    def segment(length,rise=0,jump=0):
        nonlocal x,z
        z+=jump
        spans.append([x,x+length,z,z+rise])
        x,z=x+length,z+rise
    h=value/100
    if kind in ('up','down'):
        segment(1.,math.tan(math.radians(value))*(1 if kind=='up' else -1))
    elif kind in ('stairs','drop'):
        for _ in range(3):segment(width,jump=h*(1 if kind=='stairs' else -1))
    elif kind in ('mixed','mixPush'):
        segment(.42,math.tan(math.radians(9))*.42)
        segment(width,jump=h)
        segment(width,jump=-.6*h)
    elif kind=='ridge':
        segment(.46,.095)
        segment(.20)
        segment(.46,-.095)
    else:raise ValueError(kind)
    segment(10-x)
    return spans

def scene(spans):
    # Keep all collision shapes/inertias, omit non-colliding display meshes.
    root=ET.parse('model/go2.xml').getroot()
    root.remove(root.find('asset'))
    for parent in root.iter('body'):
        for g in parent.findall("geom[@class='visual']"):parent.remove(g)
    world=root.find('worldbody')
    for i,(a,b,h,k) in enumerate(spans):
        angle=math.atan2(k-h,b-a)
        length=math.hypot(b-a,k-h)
        cx=(a+b)/2+.35*math.sin(angle)
        cz=(h+k)/2-.35*math.cos(angle)
        ET.SubElement(world,'geom',name=f'slab{i}',type='box',size=f'{length/2} 4 .35',
                      pos=f'{cx} 0 {cz}',euler=f'0 {-angle} 0')
    return ET.tostring(root)

def setup(kind,value,env=FLAT,start=.56,width=.3):
    return dict(kind=kind,value=value,env=env,spans=surface(kind,value,start,width))
def suite(split):
    dev=split=='dev'
    r=random.Random(42519 if dev else 900147)
    rows=[]
    for kind in ['flat','up','down','stairs','drop']+([] if dev else ['mixed','ridge']):
        for i in range(12 if dev else 60):
            value=0
            if kind in ('up','down'):value=[6,10,14,18][i%4] if dev else r.uniform(5,18)
            if kind in ('stairs','drop','mixed'):value=[3,5,7,9][i%4] if dev else r.uniform(3,9)
            env=[r.uniform(.58,1.1),0,0,3,r.randrange(7),r.uniform(-.04,.04),r.uniform(-.04,.04)]
            rows.append(setup(kind,value,env,r.uniform(.46,.65),r.uniform(.24,.32)))
    if not dev:
        # No terrain pushes were used to discover the controller.
        from research import stress
        for e in stress(49835,60):
            rows.append(setup('flatPush',0,e))
        for i in range(60):
            e=[r.uniform(.58,1.1),0,r.choice([-1,1])*r.uniform(55,120),
               r.uniform(1.8,3.0),r.randrange(7),r.uniform(-.04,.04),r.uniform(-.04,.04)]
            rows.append(setup('mixPush',r.uniform(3,9),e,r.uniform(.46,.65),r.uniform(.24,.32)))
    return rows

def trial(course,versions,log='-'):
    prefix=line(params('reflex'),course['env']).strip()
    spans=course['spans']
    suffix=' '.join(str(v) for seg in spans for v in seg)
    commands=''.join(f'{prefix} {v} {len(spans)} {suffix}\n' for v in versions)
    with tempfile.TemporaryDirectory(prefix='go2-course-') as tmp:
        xml=Path(tmp)/'course.xml'
        xml.write_bytes(scene(spans))
        proc=subprocess.run(['./sim',str(log),str(xml)],input=commands,text=True,
                            capture_output=True,timeout=30,check=True)
    data=[list(map(float,row.split())) for row in proc.stdout.splitlines()]
    if len(data)!=len(versions) or not all(len(a)==12 and all(map(math.isfinite,a)) for a in data):
        raise ValueError(proc.stdout)
    return data

def verdict(course,row):
    return ok(row[:10]) and row[10]>=course['spans'][-1][0] and row[11]>=7.499
def benchmark(split,versions):
    rows=suite(split)
    with ThreadPoolExecutor(10) as pool:
        for c,result in zip(rows,pool.map(lambda c:trial(c,versions),rows)):
            c['results']={str(v):a for v,a in zip(versions,result)}
    return rows
def summary(rows):
    for kind in dict.fromkeys(c['kind'] for c in rows):
        group=[c for c in rows if c['kind']==kind]
        print(kind,len(group),end=' ')
        for v in rows[0]['results']:
            pairs=[(c,c['results'][v]) for c in group]
            print('v'+v,sum(verdict(c,a) for c,a in pairs),'falls',sum(a[11]<7.499 for c,a in pairs),
                  'medX',round(statistics.median(a[0] for c,a in pairs),2),end=' | ')
        print()
if __name__=='__main__':
    split,name,*ids=sys.argv[1:]
    if split not in ('dev','test'):raise SystemExit('choose dev or test')
    path=Path(f'out/{name}.json')
    if path.exists():raise SystemExit('choose a new output name')
    rows=benchmark(split,list(map(int,ids)))
    save(path,dict(commit=subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),split=split,rows=rows))
    summary(rows)
