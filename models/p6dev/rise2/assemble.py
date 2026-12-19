from engine import *
P=root/'P6R'
def pick(fn,key):
 with np.load(fn+'.npz')as z:return z['u'][list(z['names']).index(key)]
def assembly():
 us={k:bank[k][:routes[k]['turn_start']]for k in POSES}
 with np.load('side/trim.npz')as s:us.update({k:s[k]for k in ['fr','right']})
 us['swing']=pick('compare2','y200x');us['profiles']=np.load('roll/profiles.npy')
 us['rise']=pick('fronttest','j7')
 return us
if __name__=='__main__':np.savez_compressed(P/'data/control.npz',**assembly())
