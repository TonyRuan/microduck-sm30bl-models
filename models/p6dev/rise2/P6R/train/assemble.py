from engine import *
def assembly():
 from settle import rise
 from finishroll import wave2
 q=wave2(np.load(root/'tail.npz')['xs'][200])
 from finishroll import fix,B0
 v=fix(np.array([7.5,0.,-1.,0.,0.]))
 q[:36]=v[:36];q[36:42]+=v[36:42]-B0[36:42]
 us={k:bank[k][:routes[k]['turn_start']]for k in POSES}
 with np.load(root/'side/trim.npz')as s:us.update({k:s[k]for k in ['fr','right']})
 us['swing']=q;us['profiles']=np.load(root/'roll/profiles.npy')
 us['rise']=rise(np.load(root/'braceup.npz')['xs'][7])
 return us
