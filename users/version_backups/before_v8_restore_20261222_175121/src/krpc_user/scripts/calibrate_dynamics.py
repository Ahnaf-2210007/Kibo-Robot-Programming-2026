#!/usr/bin/env python3
"""Robust delayed integrated-velocity fit. Reports evidence; never certifies settings."""
import argparse,bisect,json,math,statistics
from pathlib import Path
from analyze_run import read_source

def rotate(q,v):
    n=math.sqrt(sum(x*x for x in q));x,y,z,w=[x/n for x in q]
    a=[y*v[2]-z*v[1],z*v[0]-x*v[2],x*v[1]-y*v[0]]
    b=[y*a[2]-z*a[1],z*a[0]-x*a[2],x*a[1]-y*a[0]]
    return [v[i]+2*(w*a[i]+b[i]) for i in range(3)]

def load(path):
    rows={}
    compact={}
    for text in read_source(path)[0]:
        for line in text.splitlines():
            if any(prefix in line for prefix in ('V15_CAL_SAMPLE ','V16_CAL_SAMPLE ','V17_CAL_SAMPLE ')):
                try:
                    ts,nav,force,velocity,torque,capture,*_ = line.split('_CAL_SAMPLE ',1)[1].split()
                    t=float(ts)
                    f,v=json.loads(force),json.loads(velocity)
                    if len(f)==len(v)==3 and 0<=t-float(nav)<=.2 and all(math.isfinite(x) for x in [t,*f,*v,float(torque)]):
                        compact[t]=(t,f,v,float(torque),bool(int(capture)))
                except (ValueError,TypeError):pass
                continue
            marker='_TELEMETRY '
            if marker not in line:continue
            try:
                r=json.loads(line.split(marker,1)[1]);t=r['simulation_time'];v=r['estimated_velocity_world'];f=rotate(r['orientation_xyzw'],r['commanded_force_body'])
                if r.get('navigation_age',0)>.2 or not all(math.isfinite(x) for x in [t,*v,*f]):continue
                rows[t]=(t,f,v,r.get('torque_budget',0),r.get('capture_active',False))
            except (ValueError,KeyError,TypeError,ZeroDivisionError):continue
    return sorted((compact or rows).values())

def integrate(rows,times,start,end,col):
    i=bisect.bisect_right(times,start)-1
    if i<0 or end>times[-1]:return None
    total=[0.,0.,0.];at=start
    while at<end-1e-9:
        if i+1>=len(rows) or times[i+1]-times[i]>.6:return None
        stop=min(end,times[i+1]);dt=stop-at
        for k in range(3):total[k]+=rows[i][col][k]*dt
        at=stop;i+=1
    return total

def design(rows,lag):
    times=[r[0] for r in rows];data=[]
    # Nonoverlapping intervals avoid presenting correlated duplicates as evidence.
    i=0
    while i<len(rows)-1:
        j=bisect.bisect_left(times,times[i]+.5)
        if j>=len(rows):break
        dt=times[j]-times[i]
        f=integrate(rows,times,times[i]-lag,times[j]-lag,1);v=integrate(rows,times,times[i],times[j],2)
        if f is not None and v is not None and dt<.9:
            for k in range(3):
                x=[f[k],-v[k],dt if k==0 else 0,dt if k==1 else 0,dt if k==2 else 0]
                data.append((x,rows[j][2][k]-rows[i][2][k]))
        i=j
    return data

def solve(data,weights):
    n=5;a=[[sum(w*x[i]*x[j] for (x,y),w in zip(data,weights))+(1e-10 if i==j else 0) for j in range(n)]+[sum(w*x[i]*y for (x,y),w in zip(data,weights))] for i in range(n)]
    for i in range(n):
        pivot=max(range(i,n),key=lambda k:abs(a[k][i]));a[i],a[pivot]=a[pivot],a[i]
        if abs(a[i][i])<1e-14:raise ValueError('Insufficient excitation')
        z=a[i][i];a[i]=[x/z for x in a[i]]
        for j in range(n):
            if j!=i:
                z=a[j][i];a[j]=[a[j][k]-z*a[i][k] for k in range(n+1)]
    return [r[-1] for r in a]

def regression(data):
    w=[1.]*len(data)
    for _ in range(12):
        b=solve(data,w);res=[abs(y-sum(a*c for a,c in zip(x,b))) for x,y in data];scale=max(1e-6,1.4826*statistics.median(res));w=[min(1,1.345*scale/max(r,1e-12)) for r in res]
    return b

def error(data,b):return math.sqrt(sum((y-sum(a*c for a,c in zip(x,b)))**2 for x,y in data)/max(1,len(data)))

def report(paths,validation):
    runs=[load(p) for p in paths];candidates=[]
    for lag in [i*.05 for i in range(17)]:
        train=[];hold=[]
        for rows in runs:
            cut=int(len(rows)*.65);train+=design(rows[:cut],lag);hold+=design(rows[cut:],lag)
        if len(train)<60 or len(hold)<30:continue
        b=regression(train)
        if b[0]>0 and b[1]>=-.01:candidates.append((error(hold,b),lag,b,len(train),len(hold)))
    result={'schema_version':1,'verified':False,'source_runs':[str(p) for p in paths],
            'validation_runs':[str(p) for p in validation],'profile_supported':False,
            'limitations':['Effective delay includes estimator lag.','A fit does not establish official speed limits or physical boundaries.','Directional braking coverage and independent run validation require review.']}
    if not candidates:result['status']='insufficient_excitation_or_samples';return result
    e,lag,b,nt,nv=min(candidates);independent=sum([design(load(p),lag) for p in validation],[])
    result.update(status='diagnostic_fit',force_gain=b[0],effective_mass_kg=1/b[0],damping=b[1],disturbance=b[2:],effective_delay_seconds=lag,held_out_velocity_rmse=e,training_equations=nt,held_out_equations=nv,independent_velocity_rmse=error(independent,b) if independent else None)
    groups={}
    acceleration_groups={}
    for rows in runs:
        # Count distinct sustained braking episodes after the fitted response lag.
        times=[r[0] for r in rows]
        episode=None
        for a,z in zip(rows,rows[1:]+[rows[-1]] if rows else []):
            dt=z[0]-a[0];speed=math.sqrt(sum(x*x for x in a[2]))
            i=bisect.bisect_right(times,a[0]-lag)-1
            key=None
            if i>=0 and 0<dt<=.35 and speed>.03 and not a[4] and not rows[i][4]:
                f=rows[i][1];norm=math.sqrt(sum(x*x for x in f))
                alignment=sum(x*y for x,y in zip(f,a[2]))/max(1e-9,norm*speed)
                if norm>.025 and abs(alignment)>.85:
                    k=max(range(3),key=lambda k:abs(a[2][k]))
                    key=('accelerate' if alignment>0 else 'brake',str(k)+('+' if a[2][k]>0 else '-')+('/high_torque' if rows[i][3]>.3 else '/low_torque'))
            if episode and key!=episode[0]:
                label,start,v0=episode
                if a[0]-start>=.45:
                    phase,direction=label
                    acceleration=(speed-v0)/(a[0]-start)
                    if phase=='accelerate':acceleration_groups.setdefault(direction,[]).append(acceleration)
                    else:groups.setdefault(direction,[]).append(-acceleration)
                episode=None
            if key and episode is None:episode=(key,a[0],speed)
    result['acceleration_groups_diagnostic']={k:{'episodes':len(v),'median':statistics.median(v)} for k,v in acceleration_groups.items()}
    result['braking_groups_diagnostic']={k:{'samples':len(v),'lower_decile':sorted(v)[int(.1*(len(v)-1))]} for k,v in groups.items()}
    return result
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',nargs='+',type=Path);p.add_argument('--validation',nargs='*',default=[],type=Path);p.add_argument('--output',type=Path);a=p.parse_args()
    if set(a.input)&set(a.validation):p.error('Training and validation runs must differ')
    text=json.dumps(report(a.input,a.validation),indent=2,allow_nan=False)+'\n'
    if a.output:a.output.write_text(text)
    else:print(text,end='')
