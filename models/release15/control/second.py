from sprint import *
sc=[(1,0),(1,5),(1,10),(.85,0),(.9,5)]
if __name__=='__main__':
 vs=[]
 for rate,trim in itertools.product([.026,.024,.022,.020,.018],[-.446,-.346,-.296,-.26,-.22,-.18]):
  u=base.copy();u[5]=rate;u[28]=trim;vs.append(u)
 sample(vs,'s2.json',sc)
