import search
from search import *
def grow(side='left',u=0,wide=0,shelf=0,tall=0,back=0,cap=0,chamfer=0,inboard=0):
 pri,cuts,lands=base(side);m=pri
 if u:
  a=bb(-67,-18,u,90.,78.92,86.61)
  m+=a
 if shelf:
  v=bb(-28.9,-13.,shelf,86.,44.,86.61)
  m+=v
 if tall:
  v=bb(-44.,-19.,63.,80.,79.,tall)
  m+=v
 if back:
  m+=bb(-32.,-18.,81.7,back,53.,68.)
 if cap:
  m+=bb(-65.,-40.,93.,108.,cap,86.61)
 if wide:
  v=md.Manifold.batch_hull([bb(-30,-20,80,89,53,75),bb(-54,-28,94,wide,58,85),bb(-64,-48,94,wide,71,86.61)])
  v-=bb(-66,-34.,75,93.0,20,79.)
  v-=bb(-66,-28.9,40,81.7,20,79.)
  m+=v
 if inboard:
  v=bb(-60,-20,inboard,56.,69.,84.)
  v-=bb(-69,-28.9,40,58.,20,79.)
  m+=v
 m-=bb(-74,-45.,54.,62.7,85.95,108.)
 if chamfer:
  m-=md.Manifold.batch_hull([bb(-65,-25,93,120,20,chamfer),bb(-65,-25,85,120,20,chamfer-10)])
 m=(m-cuts).simplify(.002);m=max(m.decompose(),key=lambda m:m.volume())
 return m if side=='left' else m.mirror([0,1,0])
search.make=grow
if __name__=='__main__':
 opts={11:dict(u=56,shelf=51,wide=110,back=92,cap=68),12:dict(u=56,shelf=51,tall=96),13:dict(wide=111,back=96,cap=62),14:dict(u=61,shelf=55,wide=111,back=94,cap=70,tall=96),15:dict(back=90,cap=65),16:dict(shelf=50),17:dict(u=56,wide=109,back=94,cap=70),18:dict(tall=94),19:dict(wide=110,cap=70)}
 batch(opts,dx=2.)
