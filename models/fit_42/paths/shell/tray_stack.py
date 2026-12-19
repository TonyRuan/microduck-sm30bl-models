"""Cross-check the tray with captive nuts, cargo and the four installed screws."""
from tray_final import *
from check import mouth_transform
from open_heads import pin

def attach(st,name,s):
    i=len(st.names);mesh=as_mesh(s)
    st.names.append(name);st.solids.append(component(mesh.vertices,mesh.faces))
    st.low=np.vstack((st.low,mesh.bounds[0]));st.high=np.vstack((st.high,mesh.bounds[1]))
    st.cache[i]=s
    return i

def check(st):
    data=read(OUT/'tray/tray.json')
    nut=[];bolts=[]
    for s in (1,-1):
        for x,z in data['holes_XZ_mm']:
            P=np.array([x,s*data['tab_mating_plane_abs_y_mm'],z]);N=np.array([0.,s,0.])
            nut.append(pin(3.18,P,N,-5.9,-3.5)-pin(1.55,P,N,-6.,-3.4))
            bolts.append(pin(1.5,P,N,-8,6.)+pin(2.85,P,N,6.,7.65))
    tray=st.names.index('rear_tray')
    nuts=attach(st,'four M3 nuts',md.Manifold.batch_boolean(nut,md.OpType.Add))
    cargo=attach(st,'28x58x90 sample',md.Manifold.cube(data['cargo_size_xyz_mm']).translate(data['cargo_min_mm']))
    screws=attach(st,'four M3x14 screws',md.Manifold.batch_boolean(bolts,md.OpType.Add))
    heads=prior_heads(32)
    prev=[i for i,key in enumerate(st.names) if key.split('/')[0] in case(32)['fixed'] and (not key.endswith('_port_heads') or key in heads)]
    results={}
    results['battery_in_tray']=search(st,[cargo],[tray,nuts],np.array([0.,0.,1.]),pitch=.1)
    results['tray_fit']=search(st,[tray,nuts,cargo],prev,np.array([-1.,0.,0.]),pitch=.1)
    for seq in [32,33]:
        target=st.names.index('skin/'+case(seq)['moving'][0])
        results[seq]=search(st,[target],[tray,nuts,cargo],np.asarray(DIR[seq]),pitch=.1)
    all_tray=[tray,nuts,cargo,screws]
    step34=[i for i,key in enumerate(st.names) if key.removeprefix('skin/').split('/')[0] in case(34)['fixed'] and (not key.endswith('_port_heads') or key in prior_heads(34))]
    results[34]=search(st,step34,all_tray,np.array([1.,0.,0.]),pitch=.1)
    for seq in [35,36]:
        target=st.names.index('skin/'+case(seq)['moving'][0])
        results[seq]=search(st,[target],all_tray,np.asarray(DIR[seq]),pitch=.1)
    for name,answer in results.items():
        print(name,[(key,hit['enter'],hit['exit'],hit['peak_sample_mm3']) for key,hit in answer['contacts'].items()],flush=True)
    (HERE/'tray_stack.json').write_text(json.dumps(results,indent=2)+'\n')

if __name__=='__main__':check(BooleanStation())
