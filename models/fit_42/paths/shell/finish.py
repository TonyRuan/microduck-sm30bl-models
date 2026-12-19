"""Verify front decorations and face insertion after the final shape changes."""
from access import *
from tray_final import replace
from tray_release import sample_battery
from open_heads import pin
from assembly_checks import inspect

if __name__=='__main__':
    st=BooleanStation()
    result=[]
    added=[]
    layout=read(OUT/'frame/placement.json')
    shift=np.array(layout['official_trunk_shift_before_scaling'])
    for sign in [1.,-1.]:
        for z in (124.5,139.):
            point=(np.array([81.25,sign*31,z])+shift)*layout['scale']
            n=np.array([1.,0.,0.]);b=pin(1.50,point,n,-4.64,3.36)+pin(2.85,point,n,3.366,5.016)
            obj=as_mesh(b);index=len(st.names)
            item='panel screw '+str(len(added)+1)
            added.append(item)
            st.names.append(item);st.solids.append(component(obj.vertices,obj.faces))
            st.low=np.vstack((st.low,obj.bounds[0]));st.high=np.vstack((st.high,obj.bounds[1]))
            st.cache[index]=b
    order=ACCESSORIES[:-1]
    for j,name in enumerate(order):
        omit=order[j+1:]+(added if j==0 else [])
        q=test(st,[name],np.array([1.,0.,0.]),omit=omit,pitch=.05,length=145.)
        show(q);result.append(q)
    (HERE/'front_check.json').write_text(json.dumps(result,indent=2)+'\n')
