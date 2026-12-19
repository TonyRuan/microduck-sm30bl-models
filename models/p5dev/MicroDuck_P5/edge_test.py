from holdout import *
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--out',type=Path,default=D/'replay');a=p.parse_args()
 x=next(x for x in cases() if x['tag']=='left1_unseen')
 x.update(tag='left1_edge',plan='edge')
 print(infer((x,a.out))['route'])
