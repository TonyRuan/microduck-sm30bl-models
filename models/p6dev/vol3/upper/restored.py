from headstock import *
from inspectmesh import src
out={}
for s in 'LR':
 b=solid(tr.load(U/f'cad/head_{s}.stl'));o=solid(src(s));u=solid(tr.load(SA/f'undo_{s}.stl'));a=solid(tr.load(SA/f'crown_{s}.stl'));f=solid(tr.load(SA/f'stock_{s}.stl'));c=solid(tr.load(SA/'fixed_L.stl'))if s=='L' else f
 v=solid(blank(s,0));g=solid(blank(s,1))
 series=[o,u,a,f,c,v,g];stat={}
 for k,i,j in zip(['manual10','crown13','beak9','rear','recess','inner'],series,series[1:]):
  q=j-i;stat[k]=[q.volume(),(q^b).volume()]
 out[s]=stat
print({k:np.sum([x[k] for x in out.values()],axis=0).round(2) for k in stat},flush=True)
save(U/'restored.json',out)
