from initbrake import *
samples={}
meta={}
for tag in tags+['prone1','right3']:
 f=H/'out'/'wide_new'/tag;j=read(f.with_suffix('.json'));data=np.load(f.with_suffix('.npz'))
 r=next(z['t']for z in j['selection'] if z['choice']=='rise')
 u=data['ctrl'][:r+90].copy()
 meta[tag]={k:j[k]for k in ('case','pitch','roll','g','mu','ratio','lag','tag')}
 samples[tag]=u
save(Path('train/prelude.json'),meta)
np.savez_compressed('train/prelude',**samples)
