from evaluate import *
def demo(c):
 opts=dict(case=c,plan='matched',brace=c in ['fl','fr'],after=8.6,tries=3)
 y=run(opts,D/'tests')
 print(c, y['getup'],y['route'],y['settle'],y['rise']['max_deg'],y['rise']['stop_Nm'],flush=True)
 return y
if __name__=='__main__':
 with Pool(4)as p:
  rows=p.map(demo,['left','right','fl','fr'])
