"""Revisit joint-limit events at 1 ms resolution, including 20 ms on both sides."""
from verify_side import *
def main():
 a=argparse.ArgumentParser();a.add_argument('--root',type=Path);a.add_argument('--out',type=Path,default=HERE/'replay')
 args=a.parse_args();out=args.out;out.mkdir(exist_ok=True,parents=True)
 root=args.root or find();xml=root/'simulation/balance.xml'
 m=mj.MjModel.from_xml_path(str(xml))
 sys.path.insert(0,str(root/'geom'));from cadcheck import Guard
 g=Guard(xml=xml,groups=True)
 records=json.loads((HERE/'side_checks/random.json').read_text())['records'];report=[]
 for j,r in enumerate(records):
  p=r['settings'];pre=p['rest']
  if max(r[b]['max_excess_deg']for b in ['pre','transfer'])<=.1:continue
  stats0,x,u,_=episode(m,**p)
  assert np.allclose(stats0['up_end'],r['up_end'],atol=1.e-8)
  q=x[:,7:22];e=np.maximum(m.jnt_range[1:,0]-q,q-m.jnt_range[1:,1])/SCALE
  ix=np.flatnonzero(np.convolve((e.max(1)>.1).astype(float),np.ones(41),'same')>0)
  if not len(ix):continue
  hit=g.audit(x[ix,:22],ground=False)['hits']
  names={name:ix[np.array(v)] for name,v in hit.items()}
  union=set(j for v in names.values()for j in v)
  report.append(dict(index=j,tested=len(ix),cad_pre=sum(k<pre for k in union),cad_transfer=sum(k>=pre for k in union),hits=names))
  print(j,len(ix),len(union),list(names),flush=True)
 write(out/'events.json',dict(records=report))
if __name__=='__main__':main()
