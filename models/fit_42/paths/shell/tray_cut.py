from trim import *
from access import *
from check import prior_heads

def setup(st):
 a=st.names.index('rear_tray');stock=trimesh.load_mesh(MODEL/'rear_tray.stl')
 k=case(32)
 fixed=[i for i,key in enumerate(st.names) if key.split('/')[0] in k['fixed'] and (not key.endswith('_port_heads') or key in prior_heads(32))]
 fixtures=[st.mesh(i) for i in fixed if st.low[i,0]<-22 and st.high[i,2]>96 and st.low[i,2]<232 and st.low[i,1]<45 and st.high[i,1]>-45]
 return a,stock,fixtures,st.mesh(st.names.index('skin/body_L')),st.mesh(st.names.index('skin/body_R'))

def land_set():
 data=read(OUT/'tray/tray.json');lands=[]
 for s in [1,-1]:
    for x,z in data['holes_XZ_mm']:
        p=np.array([x,s*data['tab_mating_plane_abs_y_mm'],z]);n=np.array([0.,s,0.])
        lands.append(pin(4.1,p,n,-3.50,.0))
 return lands

def check_tray(stock,cutter):
 A=solid(stock);pieces=sorted((A-cutter).decompose(),key=lambda p:-p.volume())
 B=pieces[0].simplify(.0004);mesh=as_mesh(B);lands=land_set()
 info=dict(name='rear_tray',original_volume_mm3=A.volume(),new_volume_mm3=B.volume(),removed_pct=(1-B.volume()/A.volume())*100,
           islands_mm3=[p.volume() for p in pieces[1:] if p.volume()>.01],land_loss_mm3=[float((A^p).volume()-(B^p).volume()) for p in lands],
           valid=bool(mesh.is_volume),single_shell=len(mesh.split(only_watertight=False))==1)
 return mesh,info

if __name__=='__main__':
 st=BooleanStation()
 a,stock,fixtures,L,R=setup(st)
 for side,d in [('post',[-1,0,0]),('up',[0,0,1]),('down',[0,0,-1]),('slope',[-.6,0,1.]),('pre',None)]:
    if d:cut=sweep(stock,[L,R]+fixtures,d)
    else:cut=sweep(stock,[L],-np.array(DIR[32]))+sweep(stock,[R],-np.array(DIR[33]))
    mesh,info=check_tray(stock,cut)
    print(side,info,flush=True)
    print([(round(p.volume(),1),np.round(p.bounding_box(),1).tolist()) for p in (solid(stock)-solid(mesh)).decompose() if p.volume()>1],flush=True)
