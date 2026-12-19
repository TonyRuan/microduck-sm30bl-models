from base import *
def render():
 text=(F/'combined_render.py').read_text()
 a=text[:text.index(" if info['name']=='neck_")]
 a+=""" path=A/path
 if key in ['head_L','head_R','body_L','body_R']:rgb=cream
 if key in ('head_L','head_R'):path=D/'chin/cad'/(key+'.stl')
 if key in ['left_shin','right_shin']:
    path=D/'width/open/d4_x0'/(key+'.stl');rgb=jade
 if key=='face':rgb=[.012,.091,.124]
 if key in ['lower_bill','left_foot','right_foot']:rgb=orange
 if key=='REF_SM30BL_case':rgb=[.032,.042,.049]
 tf=Matrix(m)
 if info['name'].startswith('left_ankle__')or key=='left_foot':tf=Matrix.Translation((0,-4.,0))@tf
 if info['name'].startswith('right_ankle__')or key=='right_foot':tf=Matrix.Translation((0,4.,0))@tf
 pieces.append((key,path,rgb,tf))
"""
 a+=text[text.index('for turn,offset'):].replace('(-42,-2.02),(-94,2.04)','(-40,-2.02),(8,2.04)').replace('combined.png','simple.png')
 (D/'render15.py').write_text(a)
 a=(F/'video.py').read_text().replace('颈根减速版','原位直驱').replace('原位直驱','全身直驱')
 (D/'video15.py').write_text(a)
def motion():
 text=(F/'motion.py').read_text().replace('from design import *','from base import *').replace("from trim import preload,y","import trim as tr\nfrom trim import preload\nR=1").split("if __name__")[0]
 text=text.replace('def run(fn):','def run(fn):\n global y\n params=read(fn.with_suffix(".json"))\n y=tr.y=sole_y+np.array([-1,1])*(params["d"]+params["off"])*.001')
 text+="""
if __name__=='__main__':
 result={name:run(D/'scene'/(name+'.xml')) for name in ['reference','preload','bridge','B0','simple','flat']}
 save(D/'data/motion.json',result)
 for key,row in result.items():print(key,*[round(row[i]['equiv_peak'],4) for i in ('nod2.5','nod3.5','squat3')],row['squat3']['leg_axis'],row['squat3']['contact_ok'])
"""
 (D/'bench15.py').write_text(text)
if __name__=='__main__':render();motion()
