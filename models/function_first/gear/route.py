from pathlib import Path
p=Path(__file__).resolve().parent
s=(p/'rejected/train.py').read_text().replace('phi=np.deg2rad(38)','phi=np.deg2rad(0)')
s=s.replace('29.5,36.4','31.7,39.4').replace('26.9,30','26.9,32').replace('26.9,36.4','26.9,39.4')
s=s.replace('27.1,36.2','31.65,39.2').replace('37.55,46.65','40.55,49.65').replace('10,35,39','10,38,42')
s=s.replace('3.1,26,48','3.1,30,51').replace('5.075,26,31.2','5.075,30,35.70').replace('5.075,42.55,48','5.075,45.6,51')
s=s.replace('np.arange(-40,84)','np.arange(-63.5,44)')
s=s[:s.index(' arm=')]+""" arm=(circle(O,10)+box(-10,-24,-2,-17)).hull()
 Dn=vol(arm+ring,40.4,49.9)+vol(box(-10,-24,10,-16),26.9,31.1)+vol(box(-10,-24,-2,-16.1),30,42)
 Dn-=thru([5,-19],26.9,31.1,True)
 Dn-=thru([-5,-19],26.9,46.9,True)+cyl([-5,-19],3.32,46.9,51)
 Dn-=cyl(O,3.35,39,51)+cyl(O,5.075,43.4,51)+cyl(O,5.5,47.45,51)
""" + s[s.index(' # bearing pilot'):]
s=s[:s.index(' pad=')]+""" pad=(circle(P,6.8)+box(21.15,15.4,24.5,26)).hull()
 rib=box(20.55,19.6,24.0,26)
 car+=vol(rib,-1,9)+vol(pad,7.15,18.3)+cyl(P,6.75,15,29.1)+cyl(P,4.6,28.8,29.8)
 car-=cyl(P,1.72,-3,30.5)+vol(circle(P,5.85/np.sqrt(3),6),-2,18.1)
""" +s[s.index(" return {'A'"):]
(p/'train.py').write_text(s)
