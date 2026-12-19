"""Longer independent rollouts of short horizon search candidates."""
from search import *
import argparse
def evaluate_item(item):
    folder,ix,p,flex,dur,ratio=item
    scene=SCENE if flex==0 else spring if flex==-1 else D/f'stand{flex}.xml'
    box=limits.copy() if flex<=0 else np.array(list(read(scene.with_suffix('.json')).values()))
    xx=sim(p,dur,ratio=ratio,scene=scene)
    qmargin=np.minimum(xx[:,98:113].min(0)-box[:,0],box[:,1]-xx[:,113:128].max(0))
    margin=qmargin.copy();margin[9]+=.36
    sat=xx[:,83:98].mean(0)*100
    rms=np.sqrt(xx[:,68:83].mean(0))
    v=assess(xx,dur)
    vx=v['x']/dur
    drift=np.max(np.abs(xx[:,1]-xx[0,1]))
    cost=4*max(0,.35-min(margin))+100*(min(qmargin)<0)+500*(dur*.02**-1>len(xx)+.1)+.37*max(sat)+.15*sum(sat)+4.0*sum(rms**2)+1.2*v['slip']/.005+1.5*drift/.07+v['yaw']/.15+1.8*abs(vx-(.08 if dur>=14 else .078))/.007+6*(1-min(v['step']))+3*(1-min(v['lift']))
    return dict(id=folder+'_'+str(ix)+'_'+str(flex),cost=round(float(cost),4),flex=flex,ratio=ratio,x=v['x'],y=v['y'],speed=round(vx,4),slip=v['slip'],yaw=v['yaw'],step=v['step'],lift=v['lift'],sat=sat.round(2).tolist(),rms=rms.round(3).tolist(),margin=qmargin.round(3).tolist(),steps=len(xx),parameters=p)
def show(r):
    print(r['id'],r['ratio'], r['cost'],r['x'],r['y'],r['yaw'],r['slip'],r['step'],r['lift'],min(r['margin']),np.array(r['sat'])[[2,3,4,12,13,14]].round(1),flush=True)
def run(items,dur,workers,label):
    with ThreadPoolExecutor(workers) as pool:
        out=list(pool.map(evaluate_item,[(*x,dur,r) for x in items for r in (1.,.90)]))
    pairs=sorted(zip(out[::2],out[1::2]),key=lambda t:t[0]['cost']+.5*t[1]['cost'])
    for pair in pairs[:5]:
        for r in pair:show(r)
    (D/f'{label}_eval.json').write_text(json.dumps(pairs,indent=1))
    return pairs
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('files',nargs='+');ap.add_argument('--top',type=int,default=18);ap.add_argument('--seconds',type=float,default=9)
    ap.add_argument('--workers',type=int,default=8);ap.add_argument('--out',default='long')
    args=ap.parse_args();items=[]
    for name in args.files:
        tag,*flexes=name.split(':')
        history=read(D/(tag+'_hist.json'))
        shortlist=sorted(enumerate(history),key=lambda v:v[1]['metrics']['cost'])[:args.top]
        for flex in flexes:
            items.extend((tag,k,h['parameters'],int(flex)) for k,h in shortlist)
    pairs=run(items,args.seconds,args.workers,args.out)
