"""Check the selected shape over a common family of symmetric pose changes, without relying on friction."""
from base import *
from balance import pose_duck,evaluate
from check15 import cad,check
import grip15
def trial(label):
 s=pose_duck(label)
 v=grip15.grip(s,label!="stock")
 save(D/'data'/(label+'_grip.json'),v)
 g=cad(label)
 print('grip overlaps',g.contacts(np.array(v['qpos'])[7:]),flush=True)
 obs=[];best=[]
 for h0 in [0,5,10,15]:
    for i,j in [(-10,-20),(-20,0),(-25,0),(-30,0),(-25,5),(-30,5),(-30,10),(-30,-5)]:
        a=[]
        for n in range(0,-26,-2):
            h=h0
            # keep head from running into the ground when the neck reaches forward
            if h0>=10:h=h0+min(0,n+6)
            t=evaluate(s,n,h,(i,j,4))
            if t['torque']is not None:
                t['hits']=g.contacts(np.asarray(t['pose'])[7:])
                t['valid']=not t['hits']and t['lower']>2 and t['shell']>2 and set(t['contacts'])=={'foot','guard'} and t['torque']<.980665
            a.append(t)
        obs.append(dict(hip=i,knee=j,h=h0,cases=a))
        if all(t.get('valid',False)for t in a[2:11]):
            best.append((max(t['torque']for t in a[2:11]),i,j,h0))
        print(i,j,h0,','.join(str(round(t['torque'],2)) if t.get('valid',False)else 'X' for t in a),flush=True)
 save(D/'data'/(label+'_prone.json'),obs)
 print('best',sorted(best)[:6])
if __name__=='__main__':trial(sys.argv[1])
