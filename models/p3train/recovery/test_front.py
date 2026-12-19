from validate import *
from multiprocessing import Pool
def once(seed):return simulate('ff','ff',random=seed)
if __name__=='__main__':
 with Pool(5) as pool:out=pool.map(once,list(range(75141,75173)))
 out.append(simulate('ff','ff',dt=.0005));save('ff_test.json',out);print('passes',sum(a['ok']for a in out))
