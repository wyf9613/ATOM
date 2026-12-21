"""Offline pose screen, local axes from the expanded ATOM mobile URDF."""
import numpy as np
from clearance import urdf,rotation,root,grip,out
import csv
from math import sin,cos
from itertools import product

def rot(n,a):
    r=np.eye(3)
    i,j=(n+1)%3,(n+2)%3
    r[i,i]=r[j,j]=cos(a)
    r[i,j]=-sin(a)
    r[j,i]=sin(a)
    return r

def get(name):
    return urdf.find(f"./joint[@name='{name}']")
def parse(j):
    p=j.find('origin')
    r,b,y=map(float,p.get('rpy').split())
    return np.fromstring(p.get('xyz'),sep=' '),rot(2,y)@rot(1,b)@rot(0,r)
joints=[get(f'joint{i}') for i in range(1,7)]
limits=np.array([[float(e.find('limit').get(k)) for k in ('lower','upper')] for e in joints])
chain=[parse(e) for e in joints]
# Candidate flange rotation, not measured. Gripper local +Y is up.
clock=rot(2,-np.pi/2)
contact=clock@((grip+[0,0,51.964])/1000)
def fk(q,base):
    R=rot(2,-1.571)
    p=base.copy()
    points=[]; axes=[]
    for a,(offset,mat) in zip(q,chain):
        p=p+R@offset
        R=R@mat@rot(2,a)
        points.append(p)
        axes.append(R[:,2])
    p=p+R@contact
    return p,R,np.hstack([np.cross(axes,p-points),axes]).T
def solve(q,base,target,ref):
    for step in range(55):
        p,R,J=fk(q,base)
        err=np.r_[target-p,.5*np.cross(R.T,ref.T).sum(axis=0)]
        if np.linalg.norm(err)<1e-7 and np.trace(ref.T@R)>2.99:
            return q
        dq=np.linalg.solve(J.T@J+np.eye(6)*1e-6,J.T@err)
        q=q+dq/max(1,np.linalg.norm(dq)/.35)
    return None

def route():
    for x,y,z in [( .52,-.495,.304),(.73,-.495,.304),(.73,-.495,.219),
                  (.73,-.413,.219),(.73,-.413,.304),(.52,-.413,.304)]:
        yield np.array([x,y,z])

if __name__=='__main__':
    with (out/'reach.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['base_x','base_y','pitch','min_joint_margin_rad','start_q'])
        for dx,dy in [(0,0),(.08,-.05),(.16,-.08),(.21,-.12)]:
            for pitch in range(40,81,5):
                base=np.array([dx,dy,0.])
                ref=rotation(pitch,1)@clock.T
                best=-np.inf
                first=None
                for q in [[.45,-.85,-1.12,-1.13,1.46,.24],[1,.1,-.4,1.4,-1.1,-2.8],[.6,-1,-1.7,-1,1.7,1]]:
                    qs=[]
                    for p in route():
                        q=solve(np.array(q),base,p,ref)
                        if q is None:break
                        q=(q+np.pi)%(2*np.pi)-np.pi
                        qs.append(q)
                    if len(qs)==6:
                        score=np.min(np.minimum(qs-limits[:,0],limits[:,1]-qs))
                        if score>best:best=score;first=qs[0]
                w.writerow([dx,dy,pitch,best,first])
                print(dx,dy,pitch,round(best,3),first if best>0 and pitch==60 else '')
