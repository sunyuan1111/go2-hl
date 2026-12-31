"""Evaluate a frozen set on unseen draws, including a matched ablation."""
from research import *
import statistics as st
def params(name):
    if name=='initial':return BASE
    if name=='ablated':return params('reflex')[:12]
    return json.load(open('configs/'+name+'.json'))
def summarize(rows):
    return dict(n=len(rows),success=sum(map(ok,rows)),falls=sum(a[2]>60 or a[4]<.145 for a in rows),
                median_x=st.median(a[0] for a in rows),median_y=st.median(a[1] for a in rows),
                median_tilt=st.median(a[2] for a in rows))
if __name__=='__main__':
    tests={'level':[FLAT],'random':cases(96382,200)[1:],'strong':stress(72178,200),
           'side':[[.65,0,160,3+i*.04,3,0,0] for i in range(8)]}
    models=['initial','flat','robust','ablated','reflex']
    report={'git':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
            'params':{name:params(name) for name in models}, 'tests':{}}
    with ThreadPoolExecutor(10) as pool:
        for task,es in tests.items():
            data={'conditions':es,'summary':{},'results':{}}
            for name in (models if task=='level' else models[1:]):
                rows=evaluate(pool,[params(name)],es)[0]
                data['summary'][name]=summarize(rows)
                data['results'][name]=rows
                print(task,name,data['summary'][name],flush=True)
            report['tests'][task]=data
    save('out/report.json',report)
