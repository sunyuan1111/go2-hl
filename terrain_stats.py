import json, sys
from statistics import median
from terrain import verdict
from pathlib import Path

def stats(data):
    rows=data['rows']
    result={}
    for kind in dict.fromkeys(c['kind'] for c in rows):
        group=[(i,c) for i,c in enumerate(rows) if c['kind']==kind]
        metrics={}
        for key in rows[0]['results']:
            pairs=[(c,c['results'][key]) for i,c in group]
            passed=[a for c,a in pairs if verdict(c,a)]
            metrics[key]=dict(n=len(group),passed=len(passed),
                aborted=sum(a[11]<7.499 for c,a in pairs),
                work_per_m=round(median(a[5]/a[0] for a in passed),1) if passed else None,
                median_x=round(median(a[0] for c,a in pairs),3))
        result[kind]=metrics
    return result
if __name__=='__main__':
    data=json.loads(Path(sys.argv[1]).read_text())
    for kind,metrics in stats(data).items():
        print(kind,[(k,m['passed'],m['aborted'],m['work_per_m']) for k,m in metrics.items()])
