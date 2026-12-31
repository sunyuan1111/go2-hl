"""Probe outside the search interval. Change only the lateral force distribution."""
from evaluate import *
es=stress(207614,200)
for e in es:
    e[2]=math.copysign(185+(abs(e[2])-110),e[2])
with ThreadPoolExecutor(10) as pool:
    rows=evaluate(pool,[params('reflex')],es)[0]
result={'conditions':es,'results':rows,'summary':summarize(rows)}
save('out/limits.json',result)
print(result['summary'])
