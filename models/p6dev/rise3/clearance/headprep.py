from study import *
import pickle
def prep(i):
 a,u,x,v,w,c,r=items[i];m,p=plant(a);d=mj.MjData(m);d.qpos[:]=x;d.qvel[:]=v;d.qacc_warmstart[:]=w;d.ctrl[:]=c
 z,s,q=step(m,p,d,u[38:46]);local=(a,u,d.qpos.copy(),d.qvel.copy(),d.qacc_warmstart.copy(),d.ctrl.copy())
 z,s,q=step(m,p,d,u[46:72],True)
 return local,np.r_[q[:,14].min()/RAD,q[:,15].max()/RAD,q[:,14].argmin()/20+46,q[:,15].argmax()/20+46,gravity(s[:7])[::2,2],s[:7:2,14]/RAD]
items=pickle.load(open('../P6C/warm.pkl','rb'))
if __name__=='__main__':
 with Pool(2)as p:
  a=list(p.imap(prep,range(len(items))))
  pickle.dump([b[0]for b in a],open('hs.pkl','wb'))
  r=np.vstack([b[1]for b in a]);np.save('hs.npy',r)
  for j in np.argsort(r[:,0])[:12]:print(j,items[j][0]['tag'],r[j].round(2))
  for j in np.argsort(r[:,1])[-6:]:print(j,items[j][0]['tag'],r[j].round(2))
