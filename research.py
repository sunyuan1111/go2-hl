import json,random,subprocess,os,sys,math,threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
BASE=[2.3,.56,.285,.068,.083,-.018,65,2.2,.04,.13,.07,0]
BOUNDS=[(1.45,3.1),(.42,.73),(.245,.323),(.025,.118),(.045,.138),(-.055,.035),(40,128),(1.,4.),(-.01,.16),(.03,.32),(-.06,.25),(-.12,.12)]
NAMES='hz duty height lift reach trim kp kd spread turn rollgain phaseShift catchGain widen crouch'.split()
FLAT=[1,0,0,3,0,0,0]
def cases(seed,n):
    r=random.Random(seed)
    rows=[FLAT]
    for i in range(n):
        a=r.uniform(-math.pi,math.pi)
        force=r.uniform(20,100)
        rows.append([r.uniform(.4,1.15),force*math.cos(a),force*math.sin(a),r.uniform(2,5.6),r.randrange(7),r.uniform(-.06,.06),r.uniform(-.06,.06)])
    return rows
def line(p,e):
    return ' '.join(map(str,p+[0.]*(len(NAMES)-len(p))+e))+'\n'
local=threading.local()
def trial(args):
    p,e=args
    if not hasattr(local,'proc'):
        local.proc=subprocess.Popen(['./sim'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
    s=local.proc
    s.stdin.write(line(p,e));s.stdin.flush()
    a=list(map(float,s.stdout.readline().split()))
    if len(a)!=10 or not all(map(math.isfinite,a)):raise ValueError(a)
    return a
def ok(a):
    x,y,t,h,z,w,dr,v,end,speed=a
    return x>=2 and y<=.45 and t<=35 and h<=30 and z>=.17 and dr<=.18 and end>=.21 and abs(speed)<.1
def score(a):
    x,y,t,h,z,w,dr,v,end,speed=a
    if t>45 or z<.16:return -8
    return 2.0*min(x,2.65)-2.2*y-.028*t-.023*h-.00055*w-1.8*dr-.45*v+ok(a)*.65
def evaluate(pool,ps,es):
    a=list(pool.map(trial,((p,e) for p in ps for e in es)))
    k=len(es)
    return [a[i:i+k] for i in range(0,len(a),k)]
def fitness(aa):
    s=list(map(score,aa))
    return .8*sum(s)/len(s)+.2*min(s)
def save(path,obj):
    tmp=Path(str(path)+'.tmp')
    tmp.write_text(json.dumps(obj,indent=2))
    tmp.replace(path)
def search(name,seed,rounds,num,es,start):
    r=random.Random(seed)
    best=start
    with ThreadPoolExecutor(10) as pool,open('out/'+name+'.jsonl','x') as f:
        elites=[start]
        for g in range(rounds):
            pop=[best]
            while len(pop)<num:
                a=r.choice(elites)
                scale=.22*(.1**(g/rounds))*r.uniform(.25,1.4)
                pop.append([round(min(hi,max(lo,value+r.gauss(0,scale)*(hi-lo))),6) if r.random()<.65 else value for value,(lo,hi) in zip(a,BOUNDS)])
            rows=evaluate(pool,pop,es)
            rank=sorted(range(num),key=lambda i:fitness(rows[i]),reverse=True)
            elites=[pop[i] for i in rank[:max(2,num//8)]]
            best=elites[0]; top=rows[rank[0]]
            f.write(json.dumps(dict(g=g,env=es,pop=pop,results=rows,rank=rank))+'\n');f.flush()
            print(name,g,round(fitness(top),3),sum(map(ok,top)),[round(x,3) for x in top[0]],best,flush=True)
            save('out/'+name+'.json',best)
def stress(seed,n):
    r=random.Random(seed)
    return [[r.uniform(.45,1.1),r.uniform(-30,30),r.choice((-1,1))*r.uniform(110,185),
             r.uniform(2,5.45),r.randrange(7),r.uniform(-.06,.06),r.uniform(-.06,.06)] for _ in range(n)]
if __name__=='__main__':
    if sys.argv[1]=='flat':search('flat',123,12,64,[FLAT],BASE)
    elif sys.argv[1]=='robust':search('robust',424,12,38,cases(41,10),json.load(open('out/flat.json')))

    elif sys.argv[1]=='reflex':
        BOUNDS.extend([(0.,1.8),(-.02,.32),(-.015,.074)])
        search('reflex',587,14,36,cases(41,3)+stress(93,10),json.load(open('configs/flat.json'))+[.8,.15,.025])
