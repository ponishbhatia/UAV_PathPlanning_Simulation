"""Baseline audit of the old code. Usage: python tools/audit_baseline.py <old_code_dir>"""
import os, sys, io, contextlib, numpy as np
D=os.path.abspath(sys.argv[1] if len(sys.argv)>1 else 'legacy'); sys.path.append(D); sys.dont_write_bytecode=True
import matplotlib; matplotlib.use('Agg')
from path_planner import astar
from trajectory import *
from formation import apply_formation, get_offsets
from map_setup import obstacle_center as C, obstacle_radius as R
# smooth_drones, extracted without running simulate.py
src=open(os.path.join(D,'simulate.py')).read()
ns={'np':np}; exec("from scipy.interpolate import splprep, splev\n"+src[src.index('def smooth_drones'):src.index('os.makedirs')],ns)
p=astar(); P=np.array(p)
print('waypoints',len(p),'len',np.linalg.norm(np.diff(P,axis=0),axis=1).sum())
for name,(x,y,t) in [('time',generate_trajectory(p)),('energy',generate_min_energy_trajectory(p))]:
    with contextlib.redirect_stdout(io.StringIO()):
        s,a,d,T,e=compute_metrics(x,y,t)
    dt=np.diff(t)
    print(name,'N',len(t),'T',T,'d',d,'vmax',s.max(),'amax',a.max(),'sum a2',e,'int a2 dt',np.sum(a[:-1]**2*dt))
    dr=ns['smooth_drones'](apply_formation(x,y,t),s=5)
    D=np.array(dr)[:,:,:2]
    off=D-D.mean(0); want=get_offsets()-get_offsets().mean(0)
    print('  formation err max',np.linalg.norm(off-want[:,None,:],axis=2).max(),
          'min clearance',(np.linalg.norm(D-np.array(C),axis=2)-R).min(),
          'min drone sep',min(np.linalg.norm(D[i]-D[j],axis=1).min() for i in range(5) for j in range(i)))
