import importlib.util,math
from pathlib import Path
spec=importlib.util.spec_from_file_location('fit',Path(__file__).resolve().parents[1]/'scripts/calibrate_dynamics.py')
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
rows=[];v=[0.,0.,0.];dt=.05;delay=4;forces=[]
for i in range(2400):
    t=i*dt;f=[.065*math.sin(t*(.7+k*.21))+.025*math.cos(t*(1.7+k*.17)) for k in range(3)]
    rows.append((t,f,v[:],0,False));forces.append(f)
    old=forces[max(0,i-delay)]
    for k in range(3):v[k]+=dt*(.28*old[k]-.035*v[k]+.001*(k-1))
fits=[]
for lag in [i*.05 for i in range(9)]:
    train=m.design(rows[:1600],lag);test=m.design(rows[1600:],lag);b=m.regression(train);fits.append((m.error(test,b),lag,b))
e,lag,b=min(fits)
assert abs(lag-.2)<=.051 and abs(b[0]-.28)<.02 and abs(b[1]-.035)<.015,(lag,b)
assert e<.001
print('Delayed integrated dynamics synthetic recovery: PASS')

import tempfile
with tempfile.TemporaryDirectory() as directory:
    log=Path(directory)/'calibration.log'
    log.write_text('V15_CAL_SAMPLE 1.0 0.99 [0.1,0,0] [0.05,0,0] 0.2 0 [0,0,0] [0,0,0,1]\n')
    assert m.load(log)==[(1.,[.1,0,0],[.05,0,0],.2,False)]
