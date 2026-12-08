"""Rigid CAD geometry and inertial properties used to assemble the flexible Newton arm."""
from pathlib import Path
import json, os, sys
sys.modules.setdefault("_wmi", None)
import numpy as np
import newton
import warp as wp
ROOT=Path(__file__).resolve().parents[1]
wp.config.kernel_cache_dir=os.environ.get("WARP_CACHE_PATH",str(ROOT/".cache/warp"))
MODEL_PATH=ROOT/"assembly/robot.json"
CURRENT_PEN="r8_pla_pen43.5"
GRAVITY=np.array([0.,0.,-9.80665])

def rotation(axis,angle):
    a=np.asarray(axis);x,y,z=a
    skew=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+np.sin(angle)*skew+(1-np.cos(angle))*(skew@skew)

def shift(m,c):
    return m*(np.dot(c,c)*np.eye(3)-np.outer(c,c))

class Robot:
    def __init__(self,payload_kg=0.,payload_com_tool_m=(0.,0.,0.),*,include_tool_adapter=None):
        self.tool_configuration = CURRENT_PEN
        if include_tool_adapter not in (None, CURRENT_PEN):
            raise ValueError(f"The R8 assembly uses {CURRENT_PEN}")
        self.data = json.loads(MODEL_PATH.read_text(encoding="utf8"))
        self.m=np.array([x['mass_kg'] for x in self.data['links'][1:]])
        self.c=np.array([x['com_m'] for x in self.data['links'][1:]])
        self.I=np.array([x['inertia_com_kg_m2'] for x in self.data['links'][1:]])
        self.offset=np.array([x['origin_parent_m'] for x in self.data['joints']])
        self.axes=np.array([x['axis'] for x in self.data['joints']],dtype=float)
        self.tool=np.array(self.data['tool']['origin_parent_m'])
        self.payload_kg=payload_kg
        self.payload_com_tool_m=np.asarray(payload_com_tool_m)
        if payload_kg:
            # A point payload at the specified tool COM; no gripper inertia invented.
            point=self.tool+rotation([0,1,0],np.pi/2)@self.payload_com_tool_m
            old_m=self.m[-1];old_c=self.c[-1].copy()
            total=old_m+payload_kg
            combined=(old_m*old_c+payload_kg*point)/total
            self.I[-1]+=shift(old_m,old_c-combined)+shift(payload_kg,point-combined)
            self.c[-1]=combined;self.m[-1]=total

    def kinematics(self,q):
        positions=[];rotations=[];axes=[]
        p=np.zeros(3);r=np.eye(3)
        for d,a,angle in zip(self.offset,self.axes,q):
            p=p+r@d;axes.append(r@a);r=r@rotation(a,angle)
            positions.append(p.copy());rotations.append(r.copy())
        return np.array(positions),np.array(rotations),np.array(axes)

    def tcp(self,q):
        p,r,_=self.kinematics(q)
        return p[-1]+r[-1]@self.tool

    def inverse_dynamics(self,q,qd,qdd,gravity=GRAVITY):
        """Rigid-body Newton-Euler recursion, SI units, all wrenches in world axes."""
        p=np.zeros(3);r=np.eye(3);w=np.zeros(3);alpha=np.zeros(3);acc=np.zeros(3)
        positions=[];axes=[];forces=[];moments=[]
        for i in range(6):
            displacement=r@self.offset[i]
            p=p+displacement
            acc=acc+np.cross(alpha,displacement)+np.cross(w,np.cross(w,displacement))
            axis=r@self.axes[i]
            alpha=alpha+axis*qdd[i]+np.cross(w,axis*qd[i])
            w=w+axis*qd[i]
            r=r@rotation(self.axes[i],q[i])
            lever=r@self.c[i]
            acc_com=acc+np.cross(alpha,lever)+np.cross(w,np.cross(w,lever))
            force=self.m[i]*(acc_com-gravity)
            inertia=r@self.I[i]@r.T
            moment=inertia@alpha+np.cross(w,inertia@w)+np.cross(lever,force)
            positions.append(p.copy());axes.append(axis);forces.append(force);moments.append(moment)
        tau=np.zeros(6)
        for i in range(5,-1,-1):
            tau[i]=np.dot(axes[i],moments[i])
            if i:
                moments[i-1]+=moments[i]+np.cross(positions[i]-positions[i-1],forces[i])
                forces[i-1]+=forces[i]
        return tau

    def gravity(self,q):
        return self.inverse_dynamics(q,np.zeros(6),np.zeros(6))

    def mass_matrix(self,q):
        return np.column_stack([self.inverse_dynamics(q,np.zeros(6),e,gravity=np.zeros(3)) for e in np.eye(6)])

    def energy(self,q,qd):
        p,r,_=self.kinematics(q)
        centers=p+np.einsum('nij,nj->ni',r,self.c)
        potential=-np.sum(self.m[:,None]*centers*GRAVITY)
        return .5*qd@self.mass_matrix(q)@qd+potential

