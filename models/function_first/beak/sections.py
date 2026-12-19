from base import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
fig,axes=plt.subplots(4,2,figsize=(13,14))
cs={'head_carrier':'crimson','head_L':'#789','head_R':'#789','lower_bill':'teal','mouth__F01_fixed_saddle':'#d79922','head_roll__F01_fixed_saddle':'#d79922'}
for n in head:
 m=mesh(n)
 for ax,(i,q) in zip(axes.flat,[(2,330),(2,333),(2,339),(2,345),(0,-25),(0,0),(0,15),(0,25)]):
    j,k=[a for a in range(3) if a!=i]
    s=m.section(plane_origin=q*np.eye(3)[i],plane_normal=np.eye(3)[i])
    if s is not None:
       for p in s.discrete: ax.plot(p[:,j],p[:,k],lw=1 if n in cs else .4,color=cs.get(n,'#aaa'))
    ax.set_aspect('equal');ax.tick_params(labelsize=7); ax.grid(alpha=.2);ax.set_title('XYZ'[i]+str(q),fontsize=9)
    if i==0:ax.set_ylim(320,370)
    else:ax.set_xlim(-55,70)
fig.tight_layout();fig.savefig(D/'sections.png',dpi=95)
print(parts['head_carrier'])
