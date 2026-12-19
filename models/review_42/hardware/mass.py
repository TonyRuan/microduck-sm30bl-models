"""Estimate the separate fastener / wiring allowance from the released print BOM."""
from collections import Counter
import csv
from pathlib import Path
import json
import math
import numpy as np

HERE=Path(__file__).resolve().parent
PROJECT=HERE.parents[1]
BOM=HERE.parent/'print/整机BOM.csv'
ROUTES=HERE.parent/'print/接口装配次序.csv'
CAD=PROJECT/'compact_small/outputs'
PI=math.pi
LABEL={'shaft':'原配中心螺钉','washer':'M3 小平垫','b14':'M3×14 低圆头','b8':'M3×8 低圆头',
       'c12':'M3×12 沉头','c6':'M3×6 沉头','c8':'M3×8 沉头','m2':'M2×8 沉头',
       'n3':'M3 普通六角螺母','n2':'M2 普通六角螺母','i57':'M3 热熔铜螺母','i4':'M3 短热熔铜螺母'}
# Comparative scenarios, not supplier tolerance specifications.
SCENARIOS={
'light':(7.70,8.20,.70,.55,.86,.60,.09,.14,1.0,1.20,1.5),
'nominal':(7.85,8.45,.79,.61,.92,.76,.13,.205,1.2,1.35,2.2),
'heavy':(8.00,8.70,.90,.77,.98,.95,.23,.33,1.55,1.5,3.2)}
def disk(d):return PI*d*d/4
def unit_values(scenario):
    steel,brass,thread,head,nut,insert,length,copper,jacket,pvc,plugs=SCENARIOS[scenario]
    def metallic(volume):return volume*steel/1000
    def button(L):
        # Effective head fill includes socket and domed outer surface.
        return metallic(disk(3)*thread*L+head*disk(5.7)*1.65)
    def sunk(d,L):
        # Nominal head diameter 2d; 90-degree frustum, total length includes head.
        z=d/2
        shaft=disk(d)*thread*(L-z)
        cone=PI*z*((2*d)**2+d*2*d+d*d)/12
        return metallic(shaft+cone*(.72+.16*(head-.55)/.22))
    def hexnut(d,af,z):
        return metallic((math.sqrt(3)*af**2/2-disk(d)*thread)*z*nut)
    def brass_insert(z):
        return (disk(4.6)-disk(3)*thread)*z*brass*insert/1000
    values=dict(shaft=button(6),washer=metallic((disk(6)-disk(3.2))*.50),
                b14=button(14),b8=button(8),c12=sunk(3,12),c6=sunk(3,6),c8=sunk(3,8),m2=sunk(2,8),
                n3=hexnut(3,5.5,2.4),n2=hexnut(2,4.,1.6),i57=brass_insert(5.7),i4=brass_insert(4.))
    wire=4*length*(8.96*copper+pvc*(disk(jacket)-copper))+plugs
    return values,wire

def all_parts():
    placement=json.loads((CAD/'frame/placement.json').read_text())
    with ROUTES.open(encoding='utf-8-sig') as f:ports=list(csv.reader(f))[1:]
    joints=placement['joints']
    assert len(ports)==36 and len({(r[1],r[2]) for r in ports})==36
    assert sum(int(r[4]) for r in ports)==144
    units,wire=unit_values('nominal')
    counts=Counter()
    lst=[];joint_table={}
    def group(name,motion,items,matrix=None,kind='fasteners'):
        weights=[];points=[]
        for key,point in items:
            if key=='wire':mass=wire
            else:mass=units[key];counts[key]+=1
            weights.append(mass)
            points.append((matrix@np.r_[point,1.])[:3] if matrix is not None else point)
        grams=sum(weights)
        lst.append(dict(name=name,motion=motion,mass_g=grams,com_mm=np.average(points,axis=0,weights=weights).tolist(),kind=kind))
        return grams
    for name,j in joints.items():
        T=np.array(j['matrix'])
        used=[r[2] for r in ports if r[1]==name]
        assert used.count('moving')==1 and len(used) in (2,3)
        fixed=[];moving=[]
        for x in (-4.9,4.9):
            for y in (-34.2,14.2):
                fixed.extend([('c12',[x,y,29.9]),('n3',[x,y,34.05])])
        for x in (-9.35,9.35):
            fixed.extend([('m2',[x,0,-5.4]),('n2',[x,0,-3.3])])
        moving.extend([('b14',[0,0,-7.4]),('washer',[0,0,-2.5]),('n3',[0,0,-14.11]),('shaft',[0,0,45.55])])
        for x,y in ((0,8.25),(0,-8.25),(8.25,0),(-8.25,0)):
            moving.append(('c6',[x,y,48.2]))
        for x in (-5,5):
            moving.extend([('c8',[x,19,47.95]),('i57',[x,19,44.05])])
        for port in used:
            if port=='moving':
                for x in (-5,5):
                    for z in (11,23):moving.extend([('b8',[x,25.2,z]),('n3',[x,20.8,z])])
            else:
                sign={'fixed+':1,'fixed-':-1}[port]
                for y in (-16,-4):
                    for z in (11,23):fixed.extend([('b8',[20.7*sign,y,z]),('n3',[16.3*sign,y,z])])
        f=group(name+'__fasteners_fixed',j['fixed_motion'],fixed,T)
        m=group(name+'__fasteners_moving',j['moving_motion'],moving,T)
        w=group(name+'__wire',j['fixed_motion'],[('wire',[0,-17.55,-8])],T,kind='wires')
        joint_table[name]=dict(fixed_g=f,moving_g=m,wire_g=w,ports=used)
    tray=json.loads((CAD/'tray/tray.json').read_text())
    yf=tray['tab_mating_plane_abs_y_mm']
    tray_h=[];face_h=[]
    for sign in (-1,1):
        for x,z in tray['holes_XZ_mm']:
            tray_h.extend([('b14',[x,sign*(yf+.8),z]),('n3',[x,sign*(yf-4.7),z])])
        for z in (124.5,139.):
            p=np.array([81.25,sign*31,z+placement['official_trunk_shift_before_scaling'][2]])*placement['scale']
            face_h.extend([('b8',p+[.9,0,0]),('i4',p-[2,0,0])])
    group('rear_tray__fasteners',None,tray_h)
    group('face__fasteners','head_roll',face_h)
    with BOM.open(encoding='utf-8-sig') as f: rows=list(csv.reader(f))[1:]
    bom={r[1]:int(r[4]) for r in rows if r[0]=='紧固件' or r[1]==LABEL['shaft']}
    assert {LABEL[k]:n for k,n in counts.items()}==bom
    values={}
    for mode in SCENARIOS:
        vals,wire=unit_values(mode)
        fast=sum(vals[k]*n for k,n in counts.items())
        values[mode]=dict(fasteners=fast,wires=wire*len(joints),combined=fast+wire*len(joints))
    assert abs(values['nominal']['combined']-sum(v['mass_g'] for v in lst))<1e-7
    return dict(units='g, mm. com_mm = world CAD neutral pose, motion null = torso.',counts={LABEL[k]:n for k,n in counts.items()},
                totals_g=values['nominal'],sensitivity_g=values,nominal_per_piece_g={LABEL[k]:units[k] for k in counts},joints=joint_table,lumps=lst)
if __name__=='__main__':
    result=all_parts()
    (HERE/'mass.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    print(result['sensitivity_g']);print(result['joints']['neck_pitch'],result['joints']['left_knee']);print(result['lumps'][-2:])
