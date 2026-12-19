"""Search both support sides for a static toe-lift equilibrium on the actual fitted geometry."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution
from scipy.spatial import ConvexHull

from gravity import model, patches
from reference import OUT, ROOT, mesh_part
sys.path.insert(0,str(ROOT/'work/loads'))
from single_support import PoseModel
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from verify import items_for, Checker, motion_maps


class SingleFoot(PoseModel):
    def __init__(self,layout,parts,side,grams):
        self.joints=layout['joints']
        self.names=[None,*self.joints]
        self.index={name:i for i,name in enumerate(self.names)}
        self.parent=[-1]+[self.index[j['parent']] for j in self.joints.values()]
        self.center=np.array([[0.,0,0]]+[j['center'] for j in self.joints.values()])
        self.axis=np.array([[0.,0,0]]+[j['axis'] for j in self.joints.values()])
        other='right' if side=='left' else 'left'
        self.stance,self.swing=[self.index[s+'_ankle'] for s in (side,other)]
        foot=mesh_part(next(p for p in parts if p['name']==other+'_foot'))
        self.swing_vertices=foot.vertices[ConvexHull(foot.vertices).vertices]
        self.boundary=ConvexHull(patches(parts)[side]).equations
        self.masses=np.zeros(len(self.names))
        moments=np.zeros((len(self.names),3))
        for it in model(parts,layout,grams):
            i=self.index[it.body];m=it.mass_g*.001
            self.masses[i]+=m
            moments[i]+=m*it.com_mm
        self.neutral_com=moments/self.masses[:,None]
        self.total=self.masses.sum();self.subtree_masses=self.masses.copy()
        self.in_stance_chain=[False]*len(self.names);i=self.stance
        while i>=0:
            self.in_stance_chain[i]=True;i=self.parent[i]
        for i in range(len(self.names)-1,0,-1):self.subtree_masses[self.parent[i]]+=self.subtree_masses[i]


def run(side,layout,parts,checker,hulls,motion):
    variants={'A2':(102.,.980665),'A1_limited':(96.,.784532)}
    models={k:SingleFoot(layout,parts,side,g) for k,(g,_) in variants.items()}
    keys=list(layout['joints'])
    active=[i for i,k in enumerate(keys) if k!='mouth']
    ranges=[]
    for i in active:
        k=keys[i]
        limit=75 if k.endswith(('hip_pitch','knee','ankle')) else 45
        lo,hi=[motion[k][s]['last_clear_test_deg'] for s in ['-1','1']]
        ranges.append((max(-limit,min(0,lo+1)),min(limit,max(0,hi-1))))
    def expand(v):
        values=np.atleast_2d(v)
        if v.ndim==1:values=v[:,None]
        q=np.zeros((len(keys),values.shape[1]));q[active,:]=values
        return q
    def cost(x):
        q=expand(x);val=np.zeros(q.shape[1])
        for key,m in models.items():
            _,mar,z,t=m.solve(q)
            f=np.max(np.abs(t),axis=1)/variants[key][1]
            val+=4*np.maximum(2-mar,0)+3*np.maximum(2-z,0)+15*np.maximum(0,f-.96)+.02*f+.75*np.maximum(z-18.,0)
        val+=.000002*(q*q).sum(axis=0)
        return val
    candidates=[]
    for seed in (13,47,88):
        opt=differential_evolution(cost,ranges,seed=seed,maxiter=115,popsize=10,vectorized=True,polish=False,updating='deferred',tol=.0007)
        for ix in np.argsort(opt.population_energies)[:24]:
            q=expand(opt.population[ix])[:,0];candidates.append((float(opt.population_energies[ix]),q))
    # Also search the collision-free neighbourhood of the actual standing pose.
    # Beam candidates are filtered using all fitted solid geometries, so viable
    # intermediate combinations are available for the next local refinement.
    standing=json.loads((OUT/'validation/stance.json').read_text())['selected_angle_deg']
    initial=np.array([standing if keys[i]=='left_ankle' else -standing if keys[i]=='right_ankle' else 0. for i in active])
    rng=np.random.default_rng(416)
    low,high=np.array(ranges).T
    # Include purposeful weight shifts, with the other leg tucked or extended.
    # Global independent all-axis samples often tangle the head or both legs
    # before turning either hip far enough to get close to single support.
    swing='right' if side=='left' else 'left'
    cols={keys[i]:idx for idx,i in enumerate(active)}
    grid=np.repeat(initial[None,:],12000,axis=0)
    pitch=rng.uniform(8.,38.,len(grid))
    grid[:,cols['left_ankle']]=pitch
    grid[:,cols['right_ankle']]=-pitch
    for leg in (side,swing):
        for axis in ('hip_roll','hip_yaw','hip_pitch','knee'):
            col=cols[leg+'_'+axis]
            span=32 if axis in ('hip_pitch','knee') else 18
            grid[:,col]=rng.uniform(max(-span,low[col]),min(span,high[col]),len(grid))
    for k in ('neck_pitch','head_pitch','head_roll'):
        col=cols[k];grid[:,col]=rng.uniform(max(-7.,low[col]),min(7.,high[col]),len(grid))
    grid=np.clip(grid,low,high)
    weights=cost(grid.T)
    frontier=[initial]
    for ix in np.argsort(weights)[:180]:
        trial=grid[ix];q=expand(trial)[:,0]
        if not checker.collisions(dict(zip(keys,q))):
            frontier.append(trial);candidates.append((float(weights[ix]),q))
            if len(frontier)>=5:break
    for sigma in (5.,8.,9.,8.,7.,5.,4.,3.,2.):
        v=np.vstack([np.clip(seed+rng.normal(0,sigma,(125,len(active))),low,high) for seed in frontier]+[np.array(frontier)])
        v=np.unique(np.round(v,5),axis=0)
        scores=cost(v.T);pool=[]
        tested=0
        for idx in np.argsort(scores):
            trial=v[idx];q=expand(trial)[:,0]
            if any(np.linalg.norm(trial-prior)<2. for prior in pool):continue
            tested+=1
            if not checker.collisions(dict(zip(keys,q))):
                pool.append(trial);candidates.append((float(scores[idx]),q))
                if len(pool)>=5:break
            if tested>=85:break
        if pool:frontier=pool
    best=None
    for val,q in sorted(candidates,key=lambda t:t[0]):
        pose={k:float(v) for k,v in zip(keys,q)}
        hits=checker.collisions(pose)
        maps=motion_maps(layout['joints'],pose);base=np.linalg.inv(maps[side+'_ankle'])
        floor=min(float(np.min(h@(base@maps[it['motion']])[2,:3])+(base@maps[it['motion']])[2,3]) for it,h in zip(checker.items,hulls))
        readings={k:m.describe(q,variants[k][1]) for k,m in models.items()}
        success=not hits and floor>=-.025 and all(z['sole_margin_mm']>=1.9 and z['swing_min_z_mm']>=1.9 and z['max_rated_fraction']<=1 for z in readings.values())
        candidate=dict(q_deg=pose,geometry_hits=hits,floor_min_mm=round(floor,4),by_servo=readings,passes=success)
        order=(0 if success else 1,len(hits)+int(floor<-.025),val)
        if best is None or order<best[0]:best=(order,candidate)
        if success:break
    return dict(candidate=best[1],candidate_count=len(candidates),search_bounds_degrees=dict(zip([keys[i] for i in active],ranges)))


def main():
    layout=json.loads((OUT/'frame/placement.json').read_text());parts=json.loads((OUT/'assembly/parts.json').read_text())
    motion=json.loads((OUT/'frame/motion-check.json').read_text())['isolated']
    checker=Checker(layout['joints'],items_for(layout['joints']))
    hulls=[it['raw'].vertices[ConvexHull(it['raw'].vertices).vertices] for it in checker.items]
    results={}
    for side in ('left','right'):
        results[side]=run(side,layout,parts,checker,hulls,motion)
        c=results[side]['candidate']
        print(side,c['passes'],len(c['geometry_hits']),c['floor_min_mm'],[(k,z['sole_margin_mm'],z['swing_min_z_mm'],z['max_rated_fraction']) for k,z in c['by_servo'].items()],flush=True)
    from reference import configuration_sha256
    (OUT/'validation/single_support.json').write_text(json.dumps(dict(configuration_sha256=configuration_sha256(parts),method='Bounded posture search with the stance foot flat. Three differential-evolution runs, planted-state collision-filtered beam search and an additional 12,000 targeted weight-shift proposals per side. Requires two model variants within nominal rated static torque, support/toe clearance >=1.9 mm, no checked solid overlap or floor penetration. Isolated static pose search, no validation of an approach, gait, friction, dynamics or closed-loop control. An unsuccessful search is inconclusive.',sides=results),indent=2)+'\n')


if __name__=='__main__':main()
