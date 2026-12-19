from newyaw import *
def select():
 y=collect(read('multi.json'),5)
 a=sorted(y,key=lambda group:max(abs(x['dy']) for x in group)*1.7+sum(score(v,1000) for v in group))
 for v in a:
  vec=np.array(v[0]['ctrl']);delta=vec-R
  print(v[0]['id'],[round(q['sat'],2)for q in v],[(k,round(u,3).item())for k,u in enumerate(delta)if abs(u)>1e-6])
 return [np.array(g[0]['ctrl'])for g in a if min(v['sec']for v in g)>=20]
if __name__=='__main__':
 vs=select()[:8]+[R]
 for i,v in enumerate(vs):make('A'+str(i)+'.json',v)
 pool(vs,'friction',[(1,0,.50),(1,0,.55),(1,0,.6),(1,0,.7),(1,0,1),(.75,0,.75)],1000)
