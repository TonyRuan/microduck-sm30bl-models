from initbrake import *
def shift(u,v):
 y=u.copy();y[2:7]+=v*RAD;y[12:15]-=v[:3]*RAD
 return y
