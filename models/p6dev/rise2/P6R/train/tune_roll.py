from turnout import *
base=pick()
def bump(*a):return np.interp(np.arange(len(base)),a,[0,1,1,0])
def fix(v):
 u=base.copy();u[:,0:5]+=v[None,:]*bump(23,30,35,42)[:,None]*RAD
 return u
