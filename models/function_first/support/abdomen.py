from with_guard import *
from scipy.optimize import brentq
def rail(x,z=145,R=9):
    return np.array([[cx,y,cz] for y in (-11,-5,5,11) for cx,cz in [(x+R*np.sin(a),z-R*np.cos(a)) for a in np.deg2rad(np.arange(35,95,.5))]+[(60,z+8),(60,z-8)]])
def score(d,a):
    sol=balance(d,a,.05,(0.,.3),split=True)['results']
    return [dict(mu=u['mu'],peak=u['min_peak_nm'],axis=u.get('peak_axis'),neck=u.get('joint_Nm',np.zeros(15))[5],front=sum(c['force_N'][2] for c in u['contacts'] if c['name']=='guard'),belly=sum(c['force_N'][2] for c in u['contacts'] if c['name']=='belly'),feet=sum(c['force_N'][2] for c in u['contacts'] if c['name'].endswith('_foot'))) for u in sol]
if __name__=='__main__':
    plus=bracket+[dict(key='drive65',body='torso',g=65,com_mm=[70,35,225])]
    d=Duck(plus)
    orig=d.group[0]
    dump=[]
    for x in [0,63,68,73,78,85]:
        if x:
            vs=rail(x)
            if x==63:
                d.names.append('belly');d.clouds.append(vs);d.node=np.r_[d.node,0]
                d.extra.append((0,np.array([70,0,145]),.010));d.weight+=.010*9.80665
            d.clouds[-1]=vs
            d.group[0]=(np.vstack([orig[0],vs]),np.r_[orig[1],np.full(len(vs),len(d.names)-1)])
        for n in range(-30,16,2):
            d.pose(n=n)
            for row in d.anchors():
                a=d.loads(row)
                scores=score(d,a)
                dump.append(dict(x=x,n=n,support=a['contact'],pitch=a['body_pitch_deg'],scores=scores))
                v=scores[0]
                print(x,n,round(a['body_pitch_deg'],2),*[round(float(q),2) if q is not None else '-' for q in [v['peak'],scores[1]['peak'],v['neck'],v['front'],v['belly'],v['feet']]],flush=True)
    save(D/'survey_belly.json',dump)
