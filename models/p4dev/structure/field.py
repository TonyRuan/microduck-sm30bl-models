from plots import *
from scipy.ndimage import gaussian_filter
fig,ax=plt.subplots(5,3,figsize=(15,17),dpi=90)
for i,k in enumerate(keys):
 s=np.load(D/'trial'/f'{k}.npz')
 org=s['org'];dx=s['dx'];a=s['arr'];me=s['mask']
 edges=[np.arange(n+1)*dx+c for n,c in zip(a.shape,org)]
 for j,z in enumerate([2,1,0]):
  x,y=[t for t in range(3) if z!=t]
  extent=[edges[x][0],edges[x][-1],edges[y][0],edges[y][-1]]
  base=np.log10((gaussian_filter(a,.65).sum(z)+1.e-8)/(gaussian_filter(me.astype(float),.65).sum(z)+1.e-8));base[me.sum(z)==0]=np.nan
  ax[i,j].imshow(base.T,extent=extent,origin='lower',vmin=-2,vmax=1,cmap='Spectral_r');ax[i,j].grid(alpha=.25);ax[i,j].set_title(k+' '+'xyz'[x]+'xyz'[y])
  for q in layout[k]['ports']:
   h=np.array(q['holes']);ax[i,j].plot(h[:,x],h[:,y],'.',c='black')
fig.tight_layout();fig.savefig(D/'field.png')
