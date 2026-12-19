"""Refit tested bracket paths to new centers with rigid terminal lands and graded spans."""
import numpy as np
import trimesh
from layout import ROOT,OUT,dump,read,publish,port_record
from bridges import mesh,pp,pbox,finish,thin_neck,link_specs

OLD=ROOT/'compact/outputs/frame'

def port_distance(vertices,ports):
    distances=[]
    for p in ports:
        # Distance from the physical 3.5 mm clamping pad.
        v=vertices-np.asarray(p['center']);cols=[]
        for k,lo,hi in [('u',-9.6,9.6),('v',-9.6,9.6),('normal',-.05,3.55)]:
            coord=v@p[k];cols.append(np.maximum(0,np.maximum(lo-coord,coord-hi)))
        distances.append(np.linalg.norm(cols,axis=0))
    return np.array(distances).T

def transfer(points,oldports,newports):
    offsets=np.asarray([np.asarray(a['center'])-b['center'] for a,b in zip(newports,oldports)])
    if np.max(np.ptp(offsets,axis=0))<1e-5:return points+offsets[0]
    ds=port_distance(points,oldports)
    nearest=np.argmin(ds,axis=1)
    # Transition only in free spans; entire through-bores and clamping lands rigid.
    influence=1/np.maximum(0.05,ds-4.)**4
    weight=influence/influence.sum(axis=1,keepdims=True)
    close=np.min(ds,axis=1)<4.
    weight[close]=np.eye(len(oldports))[nearest[close]]
    return points+weight@offsets

def main():
    state=publish();prior=read(OLD/'placement.json')
    newlinks={};paths={}
    for name,prev in prior['links'].items():
        oldports=prev['ports']
        ports=[port_record(state['joints'],p['joint'],p['local_port']) for p in oldports]
        m=trimesh.load_mesh(OLD/prev['mesh'])
        m.vertices=transfer(m.vertices,oldports,ports)
        assert m.is_volume and len(m.split())==1
        m.export(OUT/prev['mesh'])
        newlinks[name]=dict(mesh=prev['mesh'],motion=prev['motion'],volume_cm3=round(m.volume/1000,4),ports=ports)
        if name in prior.get('routes',{}):
            paths[name]=[transfer(np.array(path),oldports,ports).round(4).tolist() for path in prior['routes'][name]]
    state['links']=newlinks;state['routes']=paths;dump(OUT/'placement.json',state)
if __name__=='__main__':main()
