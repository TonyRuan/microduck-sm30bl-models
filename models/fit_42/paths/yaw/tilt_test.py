from tilt import *
def run(m,rate,y_rate,tmax,ymax):
 st=m.st
 vals=[];peak=0;box=None
 for q in np.arange(.025,6.01,.05):
    theta=min(tmax,q*rate);y=min(ymax,q*y_rate);d=m.evaluate(q,theta,y)
    vals.append([q,*d])
    if d[2]<1e-5:
        r,t=about([1,0,0],[4.86,m.s*18.,175.],theta*m.s)
        t+=np.array([0.,m.s*y,-q])
        intr=st.body(m.a)^st.body(m.B[2]).transform(np.c_[r.T,-r.T@t].tolist())
        v=intr.volume()
        if v>peak:peak=v;box=(q,np.round(intr.bounding_box(),3))
 a=np.array(vals)
 print(m.s,(rate,y_rate,tmax,ymax),peak,box,'F01',a[:,1].min().round(3),'F02>1',a[a[:,0]>1,2].min().round(3),'F03>3.5',a[a[:,0]>3.5,3].min().round(3),'F03>4',a[a[:,0]>4,3].min().round(3),'F03>5',a[a[:,0]>5,3].min().round(3),flush=True)
if __name__=='__main__':
 st=FinalBench();L=Tilt(st,1);R=Tilt(st,-1)
 for vals in [(3.,.12,8.5,.35),(2.9,.115,8.3,.34),(2.8,.135,8.4,.38),(2.7,.128,8.5,.35),(2.65,.125,8.6,.40),(2.5,.12,11.,.528)]:
    for m in (L,R):run(m,*vals)
