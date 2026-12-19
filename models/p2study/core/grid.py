from explore import *
u=dict(drop=8.548,save=17)
if __name__=='__main__':
 opts=[]
 for z in [u,{}]:
  for l in [0,4,8,12]:
   for b,h,cv in [(-15,0,1),(-19,2,1),(-15,2,2),(-15,2.5,1),(-10,2,2),(-7,3,1),(-13,1,1)]:
    for tc in [2,4.33,6]:
     opts.append(dict(z,shin_in=l,ramp=h,start=b,curve=cv,times=tc))
  for k,ls in dict(inset=[4,8,12],short=[.06,.12,.16],narrow=[-6,6],padin=[-5,4,8],ballast=[-25,30,60],ankle_shift=[-8,-4,4,8],ak=[2,4,6],kk=[.6,1.2,1.8]).items():
   for h in (0,2):
    for tc in [2,4.33]:
     opts.append(dict(z,**{k:ls[0]},ramp=h,times=tc))
    for v in ls[1:]:opts.append(dict(z,**{k:v},ramp=h))
 batch(opts,'second',6)
