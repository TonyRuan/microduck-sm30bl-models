"""Linear head insertion and tool sweep checks, including previously fitted screw heads."""
from tools_head import *
new_order=(1,2,3,4,6,5,7,8,9,10,11)
routes={i:np.asarray(t['route'] or t['direction']) for i,t in TRIALS.items() if i<11}
routes[4]=np.array([.05,1.,0]);routes[4]/=np.linalg.norm(routes[4])
routes[5]=np.array([-1.,0,0])
def trial_run(test_mode=False,spacing=.1,early_exit=True):
    st=BooleanStation()
    if test_mode:
        for p in (HERE/'temp').glob('*.stl'):
            i=st.names.index(p.stem); mesh=tm.load_mesh(p)
            st.solids[i]=component(mesh.vertices,mesh.faces)
            st.low[i],st.high[i]=mesh.bounds
    groups={k:{k} for x in ORDERS for k in [x['joint'],x['receiver']]}
    placed=set();report=[];problems=[]
    def subset(names):
        ids=list(gather(st,names))
        for part in placed:
            if part.split('/')[0] in names:ids.append(st.names.index(part))
        return np.array(ids)
    for seq in new_order:
        item=ORDERS[seq-1];j=item['joint'];k=item['receiver']
        moving,fixed=groups[k],groups[j]
        full=moving|fixed
        row=dict(seq=seq,joint=j,receiver=k,already_assembled_heads=sorted(placed),moving=sorted(moving),fixed=sorted(fixed))
        if moving!=fixed:
            A=subset(moving);B=subset(fixed)
            d=routes[seq]
            finish=float(min((st.high[B][:,a].max()-st.low[A][:,a].min())/v if v>0 else (st.low[B][:,a].min()-st.high[A][:,a].max())/v for a,v in enumerate(d) if abs(v)>1e-8))
            steps=np.unique(np.r_[.02,.05,np.arange(spacing,finish+spacing,spacing)])
            hits=[]
            for step in steps:
                hit=clashes(st,A,B,d*step)
                if hit:
                    hits.append((float(step),hit))
                    if early_exit:break
            print(seq,round(finish,1),len(steps),hits[:1],hits[-1:] if len(hits)>1 else '',flush=True)
            if hits:problems.append((seq,hits[0]))
            row.update(d=d.tolist(),samples=len(steps),distance=finish,hits=hits)
        blockers=[]
        for k2,p in ports():
            if k2!=k or p['joint']!=j:continue
            n=np.asarray(p['normal'])
            for num,h in enumerate(p['holes'],1):
                for label,start,end,radius in [('L8',-4.5,3.49,1.49),('slide',5.17,13.15,2.84),('driver',5.17,20.15,1.16)]:
                    for touched in st.hits(np.asarray(h),n,start,end,radius):
                        if touched.endswith('_port_heads') and touched not in placed:continue
                        if touched.removeprefix('skin/').split('/')[0] in full:
                            blockers.append([num,label,touched])
        if blockers:problems.append((seq,blockers))
        row['tool_blockers']=blockers
        print(seq,'bolts',blockers,flush=True)
        so={'fixed+':'fixed_positive','fixed-':'fixed_negative','moving':'moving'}[item['port']]
        placed.add(j+'/'+so+'_port_heads')
        for q in full:groups[q]=full
        report.append(row)
    if not test_mode and not problems:
        (HERE/'validated_paths.json').write_text(json.dumps(report,indent=2)+'\n')
        (HERE/'solution.json').write_text(json.dumps({k:dict(d=routes[k].tolist()) for k in new_order if k in routes},indent=2)+'\n')
    print('errors',problems,flush=True)
    return problems
if __name__=='__main__':trial_run('--test' in sys.argv,spacing=.1 if '--fine' not in sys.argv else .025)
