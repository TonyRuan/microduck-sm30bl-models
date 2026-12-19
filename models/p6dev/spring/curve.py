from eq import *
import csv
def forces(q,k=.231,l0=101.9):
 P=[np.array([18.,y,285.])for y in [-9.,3.]]
 F=[np.array([-24.,y,223.])for y in [-2.,2.]]
 h=np.array([calc(q,p,f)for p,f in zip(P,F)])
 t=k*np.maximum(0,h[:,0]-l0)
 return [q,*h[:,0],*h[:,1],*t,float(h[:,1]@t/1000.)]
if __name__=='__main__':
 with open('torque.csv','w',encoding='utf-8-sig',newline='')as f:
  w=csv.writer(f);w.writerow(['颈角 °','右弦 mm','左弦 mm','右力臂 mm','左力臂 mm','右张力 N','左张力 N','双绳力矩 Nm','缩短自由长对照 Nm'])
  for q in range(-55,18):
   h=forces(q);h.append(forces(q,.077,53.)[-1]);w.writerow(h)
   if q in [-55,-53,-45,-35,-25,0,17]:print(np.round(h,3))
