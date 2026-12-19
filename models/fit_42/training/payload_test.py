"""Reweigh the trial load, recalibrate the stand preload, then evaluate the same trained policy."""
from calibrate import *
import tempfile
from control.rl.ppo import episode,configuration,digest,PPO,torch,MicroDuckWalkEnv
if __name__=='__main__':
    torch.set_num_threads(1)
    path=HERE/'runs/pilot/policy.zip'
    actor=PPO.load(path,device='cpu')
    res={}
    with tempfile.TemporaryDirectory() as tmp:
        for g in (200,225,250,275,300):
            out=Path(tmp)/str(g)
            m=generate(out,{'cargo':g})
            e=MicroDuckWalkEnv(scene=out/'scene.xml',seconds=12,randomize=False)
            r,_=episode(e,lambda obs,rng:actor.predict(obs,deterministic=True)[0],123)
            r.pop('example_footfalls',None)
            res[g]=dict(total_kg=m.body_mass.sum(),**r)
            print(g,r['reason'],r['seconds'],r['displacement_m'][0],flush=True)
    write(HERE/'results/payload.json',dict(sha256=digest(path),static_lean_deg=14.,cases_g=res))
