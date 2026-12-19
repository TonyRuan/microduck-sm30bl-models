from batch import *
if __name__=='__main__':
 for k in sys.argv[1:]:trim(k)
 conf=[(k,'tuned',2,20,1.,0,.75,0.,0.,8765,False)for k in sys.argv[1:]]
 batch(conf,'legs',5)
