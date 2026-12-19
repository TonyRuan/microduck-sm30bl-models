from batch import *
if __name__=='__main__':
 cases=[(1.,0),(1.,5),(1.,10),(.85,0),(.9,5),(.75,0),(1.,-5),(1.,-10),(.9,-5)]
 variations=[(r,l,.75,0.,0.)for r,l in cases]+[(1.,0,mu,0.,0.)for mu in [.5,1.]]+[(1.,0,.75,g,0.)for g in [-30,30]]+[(1.,0,.75,0.,v)for v in [-.03,.03]]
 modes=sys.argv[2:]
 opts=[('b10',p,2,20,*q,8765+abs(q[1]),idx==0) for idx,q in enumerate(variations) for p in modes]
 if 'm10v2' in modes:opts+=[('b10','m10v2',tc,20,1.,0,.75,0,0,8765,False)for tc in (2.5,3.,4.,6.)]
 batch(opts,sys.argv[1],7)
