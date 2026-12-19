from base import *
for k in ['head_L','head_R','lower_bill']:
 s=solid(mesh(k));print(k)
 sg=1 if k!='head_R' else -1
 for z in [329,331,334,336,339,342,345,348,352,356,361,367,380,388,400]:
    a=[x for x in range(98,154,4)]
    ys=['-'.join(str(round(b[1]*sg,1)) for b in section(s,[x,0,z],[x,90*sg,z])) for x in a]
    print(z,' '.join(f"{x}: {i}" for x,i in zip(a,ys)if i))
for k in ['head_L','head_R','lower_bill']:
 m=mesh(k); print(k,parts[k]['matrix'])
 for t in [45,50,55,60,65,70,75,80,85,90,95]:
  n=np.r_[np.sin(np.radians(t)),0,-np.cos(np.radians(t))]
  print(t,np.round(m.vertices[np.argmax(m.vertices@n)],2),max(m.vertices@n))
