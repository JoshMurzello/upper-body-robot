"""Offline MuJoCo experiment. No device interfaces. Coordinates in CAD degrees."""
import csv, itertools, json
from build import ROOT, END, mj, np

DEG=np.pi/180
OUT=ROOT/'results'
STAGE=-85.
NESTED={('J1_socket','J1_output_J2_socket'),('motor1','J1_output_J2_socket'),
        ('J1_output_J2_socket','J2_output'),('motor2','J2_output'),
        ('elbow_socket','elbow_output'),('motor3','elbow_output')}
class Block(Exception): pass

def load(name='homing'):
    return mj.MjModel.from_xml_path(str(ROOT/(name+'.xml')))

class Monitor:
    """Convex screening distinct moving assemblies. Explicit stop pairs handle nested joints."""
    def __init__(self,m):
        self.m=m
        ids=[i for i in range(m.ngeom) if m.geom_group[i]==0]
        level=lambda i:max(0,m.geom_bodyid[i]-1)
        self.pairs=[]
        for i,j in itertools.combinations(ids,2):
            if level(i)==level(j):continue
            a,b=m.geom(i).name,m.geom(j).name
            if (a,b) in NESTED:continue
            group='shelves' if 'shelf' in a else 'stand' if a in ['base','post','cube'] else 'arm'
            self.pairs.append((i,j,group,a,b))
        self.i,self.j=np.array([p[:2] for p in self.pairs]).T
        self.r2=(m.geom_rbound[self.i]+m.geom_rbound[self.j]+.12)**2
        self.best={}
    def check(self,d,phase):
        delta=d.geom_xpos[self.i]-d.geom_xpos[self.j]
        for k in np.flatnonzero(np.einsum('ij,ij->i',delta,delta)<=self.r2):
            i,j,g,a,b=self.pairs[k]
            x=mj.mj_geomDistance(self.m,d,i,j,.12,None)
            if x<.12 and (g not in self.best or x*1000<self.best[g]['mm']):
                self.best[g]=dict(mm=x*1000,pair=[a,b],phase=phase,q=(d.qpos/DEG).tolist())
            if x<=0:raise Block(f'{phase} overlap {a} / {b} at {d.qpos/DEG} deg')

def scan(m,start,end,phase):
    mon=Monitor(m); d=mj.MjData(m)
    count=1+int(np.ceil(np.max(abs(np.subtract(end,start)))/.2))
    for q in np.linspace(start,end,count):
        d.qpos[:]=q*DEG
        mj.mj_forward(m,d);mon.check(d,phase)
    return mon.best

def faces(m,d):
    return {m.geom(c.geom1).name.rsplit('_',1)[0] for c in d.contact}

class Run:
    def __init__(self,m,start,fault=''):
        self.m=m;self.d=d=mj.MjData(m)
        self.start=np.array(start,dtype=float);d.qpos[:]=self.start*DEG
        mj.mj_forward(m,d)
        self.monitor=Monitor(m);self.hold=np.zeros(3);self.fault=fault
        self.last_q=None;self.rows=[];self.contacts=[];self.n=0;self.drift=0.;self.offsets={}
    def move(self,j,phase,target=None,repeat=False):
        m,d=self.m,self.d
        sign=[1,-1,1][j]
        label=['J1_max','J2_min','J3_max'][j]
        seek=target is None
        ref=END[j,int(sign>0)]
        start=d.qpos[j]/DEG-self.start[j]
        held=[k for k in range(3) if k!=j]
        quiet=0;pressed=0;dur=0;torque=np.zeros(3)
        for step in range(11500):
            mj.mj_fwdPosition(m,d)
            # Feedback uses ideal incremental observations and rate. No contact flags drive motion.
            enc=d.qpos/DEG-self.start; vel=d.qvel/DEG
            err=self.hold-enc
            drift=max(abs(err[held]));self.drift=max(self.drift,float(drift))
            if drift>.2:raise Block(phase+' hold drift')
            if self.n%3==0 or step==0:
                if step==0 or np.max(np.abs(d.qpos-self.last_q))>=.09*DEG:
                    self.monitor.check(d,phase)
                    self.last_q=d.qpos.copy()
                self.rows.append([d.time,phase,*list(d.qpos/DEG),int(d.ncon>0)])
            obs=enc[j]; rate=vel[j]
            if self.fault=='frozen' and phase=='J1_seek' and obs>15:rate=0.;obs=15.
            if seek:
                travel=sign*(obs-start)
                if travel<-.03 or travel>(4 if repeat else abs(ref)+3):raise Block(phase+' travel bound')
                speed=sign*(3 if repeat else min(31,max(4,(abs(ref)-travel-3)*5)))
                quiet=quiet+1 if abs(rate)<.035 and travel>.2 and sign*d.ctrl[j]>.001 else 0
                if quiet>=60:
                    if abs(obs-ref)>2.5 or (repeat and abs(travel-3)>.12):raise Block(phase+' unexpected stall')
                    if faces(m,d)!={label} or pressed<50:raise Block(phase+' missing witness')
                    self.contacts.append(dict(phase=phase,t=d.time,reading=obs,angle=float(d.qpos[j]/DEG),
                                              patch=label,load_steps=pressed,depth_mm=-min(c.dist for c in d.contact)*1000))
                    self.hold[j]=obs
                    return obs
            else:
                speed=np.clip(9*(target-obs),-32,32)
                quiet=quiet+1 if abs(target-obs)<.006 and abs(rate)<.03 and d.ncon==0 else 0
                if quiet>=45:
                    self.hold[j]=target
                    return
            acc=10000*err-200*vel
            acc[j]=np.clip(72*(speed-rate),-280,280)
            mj.mj_mulM(m,d,torque,acc*DEG)
            d.ctrl[:]=torque+d.qfrc_bias-d.qfrc_passive
            if not np.isfinite(d.ctrl).all() or max(abs(d.ctrl))>8:raise Block(phase+' virtual effort')
            mj.mj_step(m,d);self.n+=1
            if d.ncon:
                if faces(m,d)!={label} or (not seek and ('unload' not in phase or step>70)):
                    raise Block(phase+' wrong contact')
                dur+=1
                if dur>220:raise Block(phase+' contact timeout')
                if any(d.efc_force[c.efc_address]>0 for c in d.contact if c.efc_address>=0):pressed+=1
        raise Block(phase+' timeout')
    def witness(self,j):
        if abs(self.d.qpos[j]/DEG)>.04 or self.d.ncon:raise Block(f'J{j+1} neutral witness')
    def home(self,j):
        a=f'J{j+1}_';sgn=[1,-1,1][j]
        first=self.move(j,a+'seek')
        self.move(j,a+'unload',first-sgn*3)
        second=self.move(j,a+'repeat',repeat=True)
        if abs(first-second)>.04:raise Block(a+'repeatability')
        self.move(j,a+'unload2',second-sgn*3)
        home=(first+second)/2-END[j,int(sgn>0)]
        if self.fault=='survey' and j==0:home+=1
        self.offsets[a[:2]]=home
        self.move(j,a+'return',home);self.witness(j)
    def run(self):
        if max(abs(self.start))>2:raise Block('outside test envelope')
        self.home(0);self.home(2)
        self.move(0,'J1_raise',self.offsets['J1']+STAGE)
        if abs(self.d.qpos[0]/DEG-STAGE)>.04:raise Block('stage')
        a,b=self.d.qpos/DEG,self.d.qpos/DEG
        a[1],b[1]=END[1]
        corridor=scan(self.m,a,b,'J2_cad_sweep')
        self.home(1)
        self.move(0,'J1_lower',self.offsets['J1'])
        mj.mj_forward(self.m,self.d)
        self.monitor.check(self.d,'finish')
        for j in range(3):self.witness(j)
        if max(abs(self.d.qvel/DEG))>.04:raise Block('moving at finish')
        return dict(result='SIM_PASS',initial_deg=self.start.tolist(),seconds=self.d.time,
                    final_deg=(self.d.qpos/DEG).tolist(),derived_from_start_deg=self.offsets,
                    max_hold_error_deg=self.drift,events=self.contacts,minimum=self.monitor.best,staged_scan=corridor)
def test_faces(m):
    d=mj.MjData(m); tested=[]
    for j in range(3):
        for side in (0,1):
            key=f'J{j+1}_'+('max' if side else 'min')
            for delta in (-.01,.01):
                d.qpos[:]=0
                if j==1:d.qpos[0]=STAGE*DEG
                d.qpos[j]=(END[j,side]+(2*side-1)*delta)*DEG
                mj.mj_forward(m,d)
                if faces(m,d)!=({key} if delta>0 else set()):raise AssertionError(key)
            tested.append(key)
    return tested

def trial(name,start,scene='homing',fault='',expected=None):
    m=load(scene)
    if fault=='missing':
        m.geom('J1_max_fixed').pos[:]+=1
    test=Run(m,start,fault)
    try:
        result=test.run()
    except Block as b:
        if expected is None or expected not in str(b):raise
        result=dict(result='SIM_BLOCK',reason=str(b),seconds=test.d.time,initial_deg=start)
    else:
        if expected:raise AssertionError('missed '+name)
        if name=='take':
            with (OUT/'take.csv').open('w',newline='') as fp:
                w=csv.writer(fp);w.writerow(['seconds','phase','J1_deg','J2_deg','J3_deg','contact'])
                w.writerows(test.rows)
    (OUT/(name+'.json')).write_text(json.dumps(result,indent=2))
    print(name,result['result'],result.get('reason',result.get('final_deg')),flush=True)

def tests():
    m=load()
    checks={'stop_brackets':test_faces(m)}
    for key,scene,start,end in [('down','homing',[0,0,0],[0,-40.25,0]),
                               ('straight','bench',[0,0,0],[STAGE,0,0])]:
        try:scan(load(scene),start,end,key)
        except Block as e:
            if 'shelf' not in str(e):raise
            checks[key]=str(e)
        else:raise AssertionError(key)
    (OUT/'checks.json').write_text(json.dumps(checks,indent=2))
    print(checks,flush=True)
    trial('frozen',[0,0,0],fault='frozen',expected='unexpected stall')
    trial('missing',[0,0,0],fault='missing',expected='travel bound')
    trial('survey',[0,0,0],fault='survey',expected='neutral witness')
    trial('centered',[0,0,0])
    trial('opposite',[-1,2,-1])
    trial('straight_run',[0,0,0],scene='bench',expected='shelf')
if __name__=='__main__':
    import sys
    OUT.mkdir(exist_ok=True)
    if '--test' in sys.argv:tests()
    else:trial('take',[1,-2,1])
