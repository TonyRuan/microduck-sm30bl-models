from core import *
import matplotlib.pyplot as plt
fig,ax=plt.subplots(4,3,figsize=(14,12),dpi=100)
for row,k in enumerate(keys):
    dat=np.load(D/'trial'/f'{k}.npz')
    orig=dat['org'];dx=float(dat['dx']);a=dat['mask'];e=dat['arr']
    for col,z in enumerate([2,1,0]):
        v=np.where(a.any(z),np.log10(e.max(z)+1e-6),np.nan)
        proj=[i for i in range(3) if i!=z];x,y=proj
        ax[row,col].imshow(v.T,extent=[orig[x],orig[x]+dx*a.shape[x],orig[y],orig[y]+dx*a.shape[y]],origin='lower',cmap='turbo',vmin=-4,vmax=1.5)
        ax[row,col].set_title(k+' '+str(x)+str(y));ax[row,col].grid(alpha=.25)
        for p in layout[k]['ports']:
            h=np.array(p['holes'])
            ax[row,col].plot(h[:,x],h[:,y],'.',c='black')
fig.tight_layout();fig.savefig(D/'checks/strain.png')
