from validate import *
g,o=models()
r=lambda q: np.radians(np.r_[[0,0,-10,-20,4],q,[0,0,10,20,-4]])
def test(q):
 a=g.contacts(r(q))
 if not a:return 0
 if o.contacts(r(q)):return 1
 return 2
for h in ('g','o'):
 ob=locals()[h]
 keep=(ob.node>=6)&(ob.node<=10)
 ob.pairs=ob.pairs[keep[ob.pairs].any(axis=1)]
def sweep():
 cases={}
 for i,k in enumerate(g.joint_names[5:10]):
  lim=audit.load(AH.parent/'fit_42/training/model/parameters.json')['joints'][k]['joint_range_deg']
  vals=np.linspace(*lim,101)
  result=np.array([test(a*np.eye(5)[i]) for a in vals])
  cases[k]={'tested':101,'baseline_hits':vals[result==1].tolist(),'new_hits':vals[result==2].tolist()}
  print(k,np.bincount(result),flush=True)
 def grid(n,step):
  hv=np.arange(-55,56,step);bv=np.arange(0,31,step)
  m=np.array([[test([n,h,0,0,b]) for h in hv]for b in bv])
  print('grid',n,m.size,np.bincount(m.flatten()),flush=True)
  return dict(n=n,h=hv.tolist(),b=bv.tolist(),map=m.tolist(),extra=[[int(hv[j]),int(bv[i])] for i,j in zip(*np.where(m==2))])
 report=dict(axes=cases,grids=[grid(-10,2),grid(-55,5),grid(0,5),grid(17,5)])
 (P/'tests/reach.json').write_text(json.dumps(report,indent=2))
sweep()
