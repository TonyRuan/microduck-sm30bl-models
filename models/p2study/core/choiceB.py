from batch import *
if __name__=='__main__':
 opts=[('b10',p,2,20,1.,l,.75,0.,0.,8765+abs(l),l==0)for l in [0,-5,-10]for p in sys.argv[1:]]
 opts+=[(c,p,2,20,1.,0,.75,0.,0.,8765,False)for c in ['balance','flat','a10','m0','m10']for p in sys.argv[1:]]
 batch(opts,'choiceB',4)
