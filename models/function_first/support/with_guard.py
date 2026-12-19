from run import *
B=D.parent/'beak'
read=lambda p:json.loads(p.read_text())
cfg=read(B/'stats/mesh.json')
old=next(x for x in read(A/'model/full.json') if x['name']=='head_R')
bracket=[dict(key='deduct_head_R',body='head_roll_link',g=-old['mass_g'],com_mm=old['com_cad_mm'])]
for key in ['guard','head_R','spacers','bolts']:
    g=read(B/'stats'/f'{key}.json')['mass'] if key in ('guard','head_R') else (4.73427 if key=='bolts' else 2.03350)
    bracket.append(dict(key='skin/head_R' if key=='head_R' else key,body='head_roll_link',stl=B/'cad'/f'{key}.stl',g=g,com_mm=cfg[key]['com_mm'] ))
if __name__=='__main__':scan('guard',bracket,[(0,0),(-10,0),(-15,0),(-25,0),(-30,5),(10,0)])
