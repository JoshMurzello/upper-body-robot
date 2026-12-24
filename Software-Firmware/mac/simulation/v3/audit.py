"""Static checks on recorded poses, independent of the velocity controller."""
from run import load,mj,np,OUT,csv,json,DEG
def check():
    with (OUT/'take.csv').open() as fp:rows=list(csv.DictReader(fp))
    take=json.loads((OUT/'take.json').read_text())
    assert len(take['events'])==6
    events=[]
    for a,b in zip(take['events'][::2],take['events'][1::2]):
        assert a['patch']==b['patch'] and a['load_steps'] and b['load_steps']
        events.append(abs(a['reading']-b['reading']))
    qs=np.asarray([[float(r[f'J{i}_deg']) for i in [1,2,3]] for r in rows])
    assert np.max(abs(qs[-1]))<.04 and max(events)<.04
    assert np.max(np.diff([float(r['seconds']) for r in rows]))<.00301
    phases=[r['phase'] for r in rows]
    def home(j):
        return [f'J{j}_{p}' for p in ['seek','unload','repeat','unload2','return']]
    unique=[x for i,x in enumerate(phases) if i==0 or phases[i-1]!=x]
    assert unique==home(1)+home(3)+['J1_raise']+home(2)+['J1_lower']
    # Probe one uncertain placement and one actual mesh vertex in the failed straight lift.
    tests={}
    for scene,shift,q in [('bench',0,[-52.25,0,0]),('homing',0,take['minimum']['shelves']['q']),
                          ('homing',10,take['minimum']['shelves']['q'])]:
        m=load(scene);d=mj.MjData(m)
        m.body('stand').pos[1]+=shift/1000
        d.qpos[:]=np.array(q)*DEG;mj.mj_forward(m,d)
        i,j=m.geom('shelf').id,m.geom('gripper').id
        mesh=m.mesh(m.geom_dataid[j])
        pts=m.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0]+mesh.vertnum[0]]
        v=(pts@d.geom_xmat[j].reshape(3,3).T+d.geom_xpos[j])*1000
        inset=np.min(np.c_[v[:,0],914.4-v[:,0],v[:,1],457.2-v[:,1],-v[:,2],v[:,2]+63.5],axis=1)
        tests[f'{scene}_plus_{shift}mm']=dict(q=q,convex_gap_mm=1000*mj.mj_geomDistance(m,d,i,j,.12,None),
                vertices_in_shelf=int(sum(inset>0)),deepest_vertex_mm=float(max(0,max(inset))))
    assert tests['bench_plus_0mm']['vertices_in_shelf']>0
    assert tests['homing_plus_0mm']['convex_gap_mm']>8
    assert tests['homing_plus_10mm']['convex_gap_mm']<0
    result=dict(repeated_contact_difference_deg=events,shelf_checks=tests)
    print(result)
    (OUT/'audit.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':check()
