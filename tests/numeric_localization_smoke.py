"""Runs on the robot's existing NumPy/SciPy environment. No ROS or SDK needed."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import math
import numpy as np
from localization import coarse_candidates,level_scan

rng=np.random.RandomState(31);scan=rng.uniform([-2,-1,-1],[3,2,1],size=(500,3))
yaw=math.pi/4;R=np.array([[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1.]])
target=scan@R.T+np.array([1.,-1.,0])
grid=dict(meta=dict(width=40,height=40,resolution=.1,origin=dict(x=-2,y=-2,yaw=0)),cells=[-1]*1600)
grid['cells'][10*40+30]=0
candidates=coarse_candidates(target,scan,grid)
assert abs(candidates[0]['x']-1)<.08 and abs(candidates[0]['y']+1)<.08
assert abs(candidates[0]['yaw']-yaw)<.01
# An upside-down sensor frame must be leveled, while removing its arbitrary yaw.
tilt=np.diag([1.,-1.,-1.]);sensor=scan@tilt
leveled=level_scan(sensor,R@tilt)
assert np.max(abs(leveled-scan))<1e-8
print('PASS numeric localization: global coarse search, heading recovery, upside-down sensor gravity alignment; no ROS or SDK.')
