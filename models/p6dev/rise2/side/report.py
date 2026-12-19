from compare import *
import csv
orig=np.load('baseline_landing_data.npy')
orig[:,:14]=np.load('base.npy')
def table(usual,fr):
 t=np.load(usual+'_data.npy')
 rows=np.load(fr+'_fr.npy')
 t[rows[:,0].astype(int),:23]=rows[:,1:]
 return t
A=table('baseline_landing','original')
B=table('adaptive','both')
for tag,z in [('previous',orig),('retain',A),('new',B)]:
 for k in ['fr','right']:
  sa=np.array([i for i,a in enumerate(jobs) if a['case']==k]);x=z[sa];mx=x.max(0)
  print(tag,k,'bad',sa[x[:,0]<.96],sa[np.any(x[:,5:7]>.001,axis=1)],sa[np.any(x[:,14:16]>.001,axis=1)],'side',np.round(mx[[4,5,6,8,9,10,11,13]],3),'landing',np.round(mx[[14,15,19,20,21]],2))
with open('results.csv','w',encoding='utf-8-sig')as f:
 w=csv.writer(f)
 w.writerow(['variant','index','case','up_x','up_y','up_z','height_m','vel_norm']+[a+'_'+b for a in ('side','landing')for b in ('seat_Nm','hard_Nm','drive_rad_s','work_J','sat_ms','head5_N','total5_N','head_peak_N','neck_max_deg')])
 for tag,z in [('previous',orig),('retain',A),('new',B)]:
  for i,a in enumerate(jobs):w.writerow([tag,i,a['case']]+list(z[i,:23]))
save('jobs.json',jobs)
for name,v in [('retain','original'),('new','both')]:
 z=np.load(v+'.npz')
 right=np.load(('baseline_landing'if name=='retain' else 'adaptive')+'.npz')['right']
 np.savez(name+'.npz',fr=z['fr'],right=right)
