"""Purely observational kinematics. No actuator interface, simulator stepping or network."""
from pathlib import Path
import hashlib, json, math, itertools
import numpy as np
import mujoco as mj

HERE=Path(__file__).resolve().parent
import os
REG=Path(os.environ.get("ARM_REGISTRATION",HERE/"registration.json"))
CONFIG=json.loads(REG.read_text())
BIASES=CONFIG["biases_deg"]
BOUNDS=np.asarray(CONFIG["bounds_deg"])
if not BIASES or BIASES[0]!=0 or not np.isfinite(BIASES).all():
    raise ValueError("Missing nominal registration or nonfinite biases")
def vector(v):
    x=np.asarray(v,dtype=float)
    if x.shape!=(3,) or not np.isfinite(x).all():raise ValueError('bad joint vector')
    return x
class Twin:
    def __init__(self):
        a=self.meta=CONFIG
        scene=HERE/'shelf.xml'
        if a['mujoco']!=mj.__version__ or hashlib.sha256(scene.read_bytes()).hexdigest()!=a['scene_sha256']:
            raise ValueError('Unexpected scene or MuJoCo version. Review registration first.')
        m=self.m=mj.MjModel.from_xml_path(str(scene))
        self.d=mj.MjData(m)
        self.R=np.array(a['R'])
        self.origin=np.array(a['offset'])
        self.offset=np.array(a['start'])
        self.inner=np.sort(np.degrees(m.jnt_range[:3]-self.offset[:,None])*np.array(a['sign'])[:,None],axis=1)
        self.inner[:,0]=np.maximum(self.inner[:,0],BOUNDS[:,0])
        self.inner[:,1]=np.minimum(self.inner[:,1],BOUNDS[:,1])
        self.mesh=a['mesh']
        self.show=[41,42,43,44,*self.mesh,69,71,73,74,75,76]
        self.groups=a['groups']
        assert [m.geom(i).name for i in [41,74,73]]==['solid_surface_for_arm','lower_footprint','task_cube_collision']
        self.pairs=[[(i,g) for i in self.mesh if k!=3 or m.geom_bodyid[i]>=5 for g in group] for k,group in enumerate(self.groups)]
        self.set_pose([0,0,0])
    def world(self,p):
        return np.asarray(p)@self.R.T*1000+self.origin
    def set_pose(self,ang,bias=0):
        d=self.d
        d.qpos[:3]=self.offset+np.radians(vector(ang)*self.meta['sign']+[0,bias,0])
        d.qpos[3:9]=0
        d.qpos[9:12]=self.meta['cube']
        mj.mj_forward(self.m,d)
    def transform(self,i):
        d=self.d
        quat=np.zeros(4)
        mj.mju_mat2Quat(quat,(self.R@d.geom_xmat[i].reshape(3,3)).ravel())
        p=self.world(d.geom_xpos[i])
        if i==74:p[2]+=500-self.meta['mm']['upper_thickness']/2
        return p.round(3).tolist()+quat.round(7).tolist()
    def nearest(self,pairs):
        return min((1000*mj.mj_geomDistance(self.m,self.d,i,j,2.,None),i,j) for i,j in pairs)
    def domain(self):
        low,high=self.m.jnt_range[:3].T
        return [int(i+1) for i in np.flatnonzero((self.d.qpos[:3]<low)|(self.d.qpos[:3]>high))]
    def wrist_sensitivity(self):
        # Only a sample over the original review's wrist offsets, with gripper fixed.
        # This is the lowest finger height relative to the infinite top plane.
        m,d=self.m,self.d
        zs=[]
        for angles in itertools.product([0,-20,20],repeat=3):
            d.qpos[3:6]=np.radians(angles)
            mj.mj_forward(m,d)
            h=[]
            for i in (65,67):
                k=m.geom_dataid[i]
                j=m.mesh_vertadr[k]
                x=m.mesh_vert[j:j+m.mesh_vertnum[k]]
                h.append(1000*(d.geom_xpos[i,2]+(x@d.geom_xmat[i,6:9]).min())+self.origin[2])
            zs.append(min(h))
        return [round(float(x),3) for x in (zs[0],min(zs),max(zs))]
    def frame(self,ang):
        a=vector(ang)
        self.set_pose(a)
        gaps=[self.nearest(p) for p in self.pairs]
        distance,i,j=min(gaps)
        segment=np.zeros(6)
        mj.mj_geomDistance(self.m,self.d,i,j,2.,segment)
        result=dict(angles=a.round(5).tolist(),outside=self.domain(),
            travel=[int(k+1) for k in np.flatnonzero((a<BOUNDS[:,0])|(a>BOUNDS[:,1]))],
            pose=[self.transform(g) for g in self.show],
            gaps=[round(x[0],3) for x in gaps],nearest=[i,j],
            link=self.m.geom(i).name,segment=self.world(segment.reshape(2,3)).round(3).tolist(),
            center=self.world(self.d.site('grasp_center').xpos).round(2).tolist())
        # Recompute both shelf distances for the two alternative registration hypotheses.
        result['fingerZ']=self.wrist_sensitivity()
        scenarios=[(gaps[0][0],gaps[1][0])]
        for bias in BIASES[1:]:
            self.set_pose(a,bias)
            scenarios.append(tuple(self.nearest(p)[0] for p in self.pairs[:2]))
        result['shelves']=np.round(scenarios,3).tolist()
        self.set_pose(a)
        return result
