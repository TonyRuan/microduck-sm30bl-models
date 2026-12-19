from model import *
def comp(k,m,h):
    p=prepare(k,m,h)
    solver=F.FE(p)
    C,_=solver.response(np.ones(len(p['cells'])))
    return dict(dx=h,cases=p['cases'],loads=p['load_counts'],cells=len(p['cells']),discarded=p['omitted'],compliance=C)
def validate(k,items,hs):
    for h in hs:
        ref=D/f'ref_{k}_{h}.json'
        if not ref.exists():save(ref,comp(k,orig(k,G),h))
        old=json.loads(ref.read_text())
        for z in items:
            trial=D/'trials'/z
            if not (trial/'cad'/f'{k}.stl').exists():continue
            m=tm.load(trial/'print'/f'{k}.stl').apply_transform(np.linalg.inv(layout(k)[0]))
            out=trial/f'{k}_check_{h}.json'
            new=comp(k,m,h)
            new.update(same_load_counts=(new['loads']==old['loads']),relative_stiffness=old['compliance']/new['compliance'])
            print(k,z,h,round(m.volume),round(new['relative_stiffness'].min(),4),new['same_load_counts'],new['discarded'],new['relative_stiffness'].round(3).tolist(),flush=True)
            save(out,new)
if __name__=='__main__':
    validate(sys.argv[1],sys.argv[3:],list(map(float,sys.argv[2].split(','))))
