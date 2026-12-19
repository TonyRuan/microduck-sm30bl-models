from extract import *
def check(mesh,s,dx):
    p=prepare(mesh,dx,s);k=FE(p)
    c,e=k.response(np.ones(len(p['cells'])))
    old=json.load(open(P/'light/body'/f'base_{s}_{dx}.json'))
    base=np.array(list(old['compliance_mm_per_N'].values()))
    assert old['clamp_nodes']+old['load_nodes']==p['load_counts']
    return dict(dx=dx,cells=len(p['cells']),omitted=p['omitted'],cases=p['cases'],compliance=c.tolist(),relative_stiffness=(base/c).tolist())
if __name__=='__main__':
 for tag in sys.argv[1:]:
  for s in 'LR':
    mesh=tm.load(D/tag/f'body_{s}.stl').apply_transform(layout(s)[1])
    for dx in [1.0,1.2]:
      rep=check(mesh,s,dx)
      (D/tag/f'FE_{s}_{dx}.json').write_text(json.dumps(rep,indent=1))
      print(tag,s,dx,np.round(rep['relative_stiffness'],3),flush=True)
