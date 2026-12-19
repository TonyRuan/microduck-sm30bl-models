"""Change only available torque on both machines, repeat the 20 s test."""
import verify as v
def trial(row):
 c,p,ratio=row
 return v.run((c,p,ratio,0,.75,0.,0.,2),False,20)
if __name__=='__main__':
 seq=[(c,p,t)for t in [1.,.975,.95,.925,.9,.875,.85,.825,.8,.775,.75,.725,.70,.675,.65,.625,.6]for c,p in [('p1','p1'),('balance','tuned')]]
 with v.mp.Pool(6) as pool:rows=pool.map(trial,seq)
 v.save(v.O/'margin.json',rows)
