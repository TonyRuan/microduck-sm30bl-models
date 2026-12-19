from gd import *
q=np.stack([np.load(f'final_{k}.npy')for k in ('fr','back','right','fl','left','fb')]);np.save('whole.npy',q);run('whole.npy',1)
