"""P4 tentative training rocker. CAD coordinates in millimetres."""
from pathlib import Path
import numpy as np,json
R0=222.;Z0=168.;SKIP=20.;XOFF=0.;Y=146.;WIDTH=5.;A=105.
def rails(r=R0,z0=Z0,skip=SKIP,xoff=XOFF,y=Y,w=WIDTH,angle=A,step=5.,theta=-12.7,H=180.):
    # The centerline, add w-radius edge/round cap to recover the nominal ground profile.
    T=np.deg2rad(-theta)
    mx=np.array([[np.cos(T),np.sin(T)],[-np.sin(T),np.cos(T)]])
    h=(r-w)*np.cos(np.deg2rad(skip))+w-z0
    zero=np.array([xoff,h])@mx.T
    out=dict(outer_radius=r,active_height=z0,start_angle=skip,end_angle=angle,off=xoff,rail_offset_y=y,contact_radius=w,mid_xz=[float(zero[0]),float(H+zero[1])],theta=theta)
    out['rails']={}
    for s in (-1,1):
     for f in (-1,1):
      th=f*np.arange(skip,angle+.1,step)*np.pi/180
      xz=((r-w)*np.c_[np.sin(th),-np.cos(th)]+np.array([xoff,h]))@mx.T
      out['rails'][('L' if s>0 else 'R')+('_front' if f>0 else '_back')]=np.round(np.c_[xz[:,0],np.full(len(th),s*y),xz[:,1]+H],5).tolist()
    return out
if __name__=='__main__':
    a=rails()
    Path(__file__).with_name('rails.json').write_text(json.dumps(a,indent=1))
    print(a['mid_xz'])
    for k,v in a['rails'].items():print(k,v[0],v[-1])
