"""Search combinations of sensor feedback, conditional branches and memory."""
import random,sys,subprocess
from terrain import *
def fitness(course,a):
    return (2*verdict(course,a)+min(a[0],2.7)*.65-.018*a[2]-.008*a[3]
            -.55*a[1]-.0003*a[5]-1.5*(a[11]<7.499))
def search(name,seed,generations):
    rng=random.Random(seed)
    # Fixed stratified subset, then rerank the finalists on all development cases.
    allrows=suite('dev')
    cases=[allrows[i] for i in [1,4,14,15,26,27,36,37,38,39,47,48,49,50,51,58]]
    seen={}
    with open('out/'+name+'.jsonl','x') as log, ThreadPoolExecutor(10) as pool:
        for gen in range(generations):
            selected=sorted(seen,key=seen.get,reverse=True)[:6]
            pop=[] if gen else [3,11,43,107,363,875,291,139,99,495]
            while len(pop)<24:
                a=rng.choice(selected) if selected and rng.random()<.92 else rng.randrange(65536)
                if selected and rng.random()<.38:
                    cross=rng.randrange(65536)
                    a=(a&cross)|(rng.choice(selected)&~cross)
                for _ in range(rng.randint(1,4)):a^=1<<rng.randrange(16)
                if a not in pop and a not in seen:pop.append(a)
            # Interleave cases and candidates to avoid unequal lengths on early falls.
            tasks=[(c,pop[i:i+4]) for c in cases for i in range(0,len(pop),4)]
            results={v:[] for v in pop}
            for (_,ids),scores in zip(tasks,pool.map(lambda x: trial(x[0],[100+j for j in x[1]]),tasks)):
                for v,a in zip(ids,scores):results[v].append(a)
            for v in pop:
                vals=[fitness(c,a) for c,a in zip(cases,results[v])]
                seen[v]=sum(vals)/len(vals)+.05*min(vals)-.006*v.bit_count()
            ranking=sorted(seen,key=seen.get,reverse=True)[:8]
            log.write(json.dumps(dict(generation=gen,results=results,score={v:seen[v] for v in pop},ranking=ranking))+'\n')
            log.flush()
            print(gen,ranking,round(seen[ranking[0]],3),flush=True)
    rows=benchmark('dev',[100+v for v in ranking])
    save('out/'+name+'.json',dict(rows=rows,split='dev'))
    summary(rows)
if __name__=='__main__':search(sys.argv[1],int(sys.argv[2]),int(sys.argv[3]))
