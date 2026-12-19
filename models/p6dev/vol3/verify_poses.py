from mixed import *
g=setup(mix())
seq=np.vstack([np.load(p)['qpos'][::25,-15:]for p in sorted((G.parent/'out/nominal_new').glob('*.npz'))])
v=motions(g,seq);v['cad']={k:sha(f)for k,f in mix().items()};v['joint_range_deg']=np.rad2deg([seq.min(0),seq.max(0)]);save(D/'poses25.json',v)
print(len(seq),v['tested'],v['added'])
