from engine import *
def begin(a):
 k=a['case'];m,p,d=setupjob(a);u=bank[k];l=routes[k]['turn_start']
 z,s,q=step(m,p,d,u[:l]);return m,p,d
def getroll(k):
 return part(k,'roll')[dict(back=1,left=0,fr=8,right=9,fb=29,fl=12)[k]:]
