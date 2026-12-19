from study import *
for k,a in A.items():
 if a['case']not in ('fl','fr','fb','left','right'):continue
 q=np.load(K/f'out/paired_new/{k}.npz')['qpos'];n=20*len(U[a['case']]);g=gravity(q[n+20*48-1:n+20*53:20]); x=q[n+20*51-1,7:];print(k,int(k in cases[:7]),g[3].round(3),np.rad2deg(x[:8]).round(1),np.rad2deg(q[n+1100:n+1300,8]).max().round(1))
