from search import *
from view import top
if __name__=='__main__':
    candidates=[(0,0),(6,0),(8,0),(6,2),(8,2)]
    g=[(d,x,b,t,n,h,k)for (d,x),(b,n),t,(h,k) in itertools.product(candidates, [(0,0),(0,-2),(6,0)], [0,6,10],[(0,0),(-1,-2),(-1,0),(0,-2),(1,2),(0,2)])]
    with mp.Pool(6,initializer=start)as pool:
        v=list(pool.imap(sample,g))
    csvwrite('fine.csv',v)
    for d,x in candidates:
        top([a for a in v if a['d']==d and a['x']==x],3)
