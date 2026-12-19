"""Audit Pollen Robotics' public Alpha walker telemetry, not the production MG motor."""
import sys, csv, hashlib, json
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
BASE="https://huggingface.co/datasets/pollen-robotics/SLAM_JJ_Salon_with_GT/resolve/e09e9f5e48db40baf059c157a12d804c033b6509/sessions/"
S={'s2': ('20261014-145737-graphite-bang','4ea716cfbb826157b9838df7da1d68fb0e672c978f2c7f58cfb668b0328953b4','cd3c51ec1df7d6dfa05c394b4d2a8bcf7f7f698158b8a9afebf42e54f67ff35c','cce69df697143519d7c2e50d9c4354f6975b6f9860a45410ce633eb73a465bc4'),
   's3': ('20261014-172242-graphite-bang','0f4f5459d9ccba018ec680a1d02c7f62d487c0a883ec39916d1d47ef356643dc','eb6aef79ce6e4a9e04b2d825ee57e8cae121467d675c58e02188a0be2aa27783','02464831bbf31e3922a662ecfa4168d45539108b0edf89538d75ce36d2091d15')}
def inputs(s,folder):
    name,*sha=S[s]
    files=[]
    for ext,path,digest in zip(['.jsonl','-meta.json','.csv'],['session/'+name+'/state.jsonl','session/'+name+'/meta.json','ground_truth/ground_truth.csv'],sha):
        dest=folder/(s+ext)
        if not dest.exists():
            import urllib.request
            url=BASE+s+'/'+path
            print('Loading',url)
            temp=dest.with_suffix(dest.suffix+'.part')
            urllib.request.urlretrieve(url,temp)
            assert hashlib.sha256(temp.read_bytes()).hexdigest()==digest
            temp.replace(dest)
        assert hashlib.sha256(dest.read_bytes()).hexdigest()==digest
        files.append(dest)
    return files
def sample(s,folder):
    path,meta,cam=inputs(s,folder)
    meta=json.loads(meta.read_text())
    names=meta['model']['joint_names']
    assert names[3]=='left_knee' and names[13]=='right_knee'
    pts=np.loadtxt(cam,delimiter=',',skiprows=1)
    ts=pts[:,0]*1.e-9
    assert np.all(np.diff(ts)>0)
    total=0; rows=[];prev=-1
    with path.open() as fd:
        for ln in fd:
            r=json.loads(ln)['params'];total+=1
            if r['t_ns']==prev:continue
            assert r['t_ns']>prev
            prev=r['t_ns']
            ok=r['policy']=='walk' and not any(r['safety'][k] for k in ['limp','fallen','picked_up'])
            rows.append((prev,ok,*r['move']['applied'],r['odom']['position'][2],r['safety']['gravity'][2],*r['currents_ma']))
    data=np.array(rows)
    t=data[:,0]*1e-9
    valid,vx,vy,w,h,g=data[:,1:7].T
    # Only keep near-straight segments with no stop, carry or data gap around the sample.
    ok=(valid>0)&(vx>.04)&(abs(vy)<.025)&(abs(w)<.25)&(h>.095)&(h<.15)&(g<-.95)
    i=np.flatnonzero(ok)
    groups=np.split(i,np.where((np.diff(i)>1)|(np.diff(t[i])>.12))[0]+1)
    samples=[];segments=[]
    for k,idx in enumerate(groups):
        ta,tb=t[idx[0]],t[idx[-1]]
        if tb-ta<1:continue
        # Fit a segment's progress along its mean facing direction from observed
        # camera poses. Do not synthesize poses during occlusion.
        loc=(ts>=ta)&(ts<=tb); times=ts[loc]; points=pts[loc]
        if len(points)<6 or np.ptp(times)<max(.8,.60*(tb-ta)) or np.max(np.diff(times))>.50:continue
        qw,qx,qy,qz=points[:,4:8].T
        heading=np.arctan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz))
        mean_angle=np.angle(np.mean(np.exp(1j*heading)))
        forward=points[:,1]*np.cos(mean_angle)+points[:,2]*np.sin(mean_angle)
        dt=times-times.mean()
        fwd=float(dt@(forward-forward.mean())/(dt@dt))
        if fwd<.04:continue
        # Keep only joint readings bracketed by the measured trunk positions.
        ii=idx[(t[idx]>=times[0])&(t[idx]<=times[-1])]
        for j in ii:
            samples.append([s,k,int(data[j,0]),round(vx[j],6),round(fwd,6),*data[j,7:].astype(int).tolist()])
        segments.append([s,k,int(data[ii[0],0]),int(data[ii[-1],0]),len(points),len(ii),round(np.ptp(times),4),round(fwd,6)])
    print(s,total,len(t),len(samples))
    return names,samples,segments
def describe(rows,names):
    if not rows:return {}
    v=np.array([r[4] for r in rows]); i=np.array([r[5:] for r in rows])
    def stats(x):
        return dict(zip(('median','p95','p99','max'),np.round(np.quantile(x,[.5,.95,.99,1]),4).tolist()))
    return dict(n=len(rows),segments=len(set((x[0],x[1]) for x in rows)),camera_forward_m_s=stats(v),
                currents_mA={name:stats(x) for name,x in zip(names,i.T)},combined_knee_mA=stats(i[:,[3,13]].ravel()))
def main():
    folder=Path(sys.argv[1]);folder.mkdir(parents=True,exist_ok=True)
    allrows=[];runs=[]
    for s in S:
        names,z,r=sample(s,folder);allrows+=z;runs+=r
    with (D/'alpha_forward.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['session','segment','time_ns','command_x_m_s','camera_forward_m_s']+[n+'_mA' for n in names]);w.writerows(allrows)
    with (D/'segments.csv').open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['session','segment','first_ns','last_ns','camera_poses','joint_samples','duration_s','camera_forward_m_s']);w.writerows(runs)
    report={s:describe([z for z in allrows if z[0]==s],names) for s in S}
    report['all']=describe(allrows,names)
    report['speed_006_010']=describe([z for z in allrows if .06<=z[4]<=.1],names)
    (D/'alpha_summary.json').write_text(json.dumps(report,indent=2)+'\n')
    for key,z in report.items():
        if z:print(key,z['n'],z['segments'],z['camera_forward_m_s'],z['currents_mA']['left_knee'],z['currents_mA']['right_knee'])
if __name__=='__main__':main()
