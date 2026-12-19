import csv,sys
def load(name):
 return [{k:(float(v) if k not in ('worst','ctrl','shape') else v) for k,v in row.items()} for row in csv.DictReader(open(name+'.csv'))]
def show(data,n=12):
 for v in data[:n]:
  print(' '.join([str(round(v[k],3)) for k in 't h a n p off dx dy yaw err sat rms hip knee ankle roll neck sum2 hgt vmax'.split()]),v.get('shape',''))
if __name__=='__main__':
 for f in sys.argv[1:]:
  s=load(f);show(s,1)
  print('best')
  show(sorted([v for v in s if v['sec']>3.5 and v['dx']>.196 and v['hgt']>4],key=lambda v:v['rms']+.004*v['sat']+.01*v['vmax']))
