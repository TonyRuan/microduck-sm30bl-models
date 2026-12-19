from studio import *
sets={
 'rescue':[('fresh','fb5',16.6,'翻身没过支点，落稳后再试'),('stalls','ff2',6.96,'双腿没跟上，先卸力再撑起'),('stalls','right0',13.7,'侧翻失手，换到另一侧发力')],
 'impact':[('fresh','prone0',6.6,'减少撑起失败后的二次撞地'),('old64','fb1',10.96,'翻身时给左髋留出间隙'),('old64','fl3',10.96,'落地时避开头部连接桥')]
}
def make(mode,preview=False):
 m,d,cam=build();clips=sets[mode];retry=mode=='rescue';version='single' if retry else 'old'
 with mj.Renderer(m,height=490,width=640,max_geom=2100)as ren,outvideo(OUT/(mode+('_preview' if preview else '')+'.mp4'))as film:
  for no,(suite,tag,end,title)in enumerate(clips):
   pair=[Trial(suite+'_'+v,tag)for v in (version,'new')];a,b=pair
   assert np.array_equal(a.z['q0'],b.z['q0'])
   assert all(a.j.get(k)==b.j.get(k) for k in ['lag','mu','g','drop_at','miss','pitch','roll','ratio'])
   print(tag,a.j['getup'],b.j['getup'],b.other[-1],flush=True)
   for n in range(round(end*25)):
    t=n/25
    if preview and n not in (1,60,round((end-.92)*25)):continue
    canvas=Image.new('RGB',(1280,720),BG);p=ImageDraw.Draw(canvas)
    def txt(x,y,s,sz,c=INK):write(p,x,y,s,sz,c)
    p.rectangle((0,0,1280,74),fill=DARK);txt(24,24,f'{no+1:02d}    /    '+TITLES[b.k],24,MINT);txt(221,23,title,26,WHITE)
    subtitle=f"{a.j['g']} g     ·     μ {a.j['mu']:.2f}     ·     延迟 {a.j['lag']} ms"
    if 'miss'in a.j:subtitle=f"2.20 s 起保持旧指令 {20*a.j['miss']} ms"
    txt(788,28,subtitle,17,'#d6ebe7');txt(1140,23,f'{t:5.2f} s',24,WHITE)
    for j,tr in enumerate(pair):
     x=j*640;tr.frame(t)
     canvas.paste(tr.draw(m,d,cam,ren),(x,74))
     badge=(['P6C    /    仅尝试一次','P6C    /    开启自救'] if retry else ['P6R    /    上轮动作','P6C    /    本轮动作'])[j]
     p.rounded_rectangle((x+19,91,x+229,128),6,fill=DARK if j else '#435458')
     txt(x+30,101,badge,18,MINT if j else WHITE)
     mark=tr.other[tr.i]
     state=tr.a
     if mark:state='已出现干涉  /  仅作诊断'
     txt(x+24,579,state,22,RED if mark or '停止' in state or '未站' in state else GREEN if tr.done or tr.retry else INK)
     txt(x+394,581,'额外干涉',17,GREY);txt(x+499,579,str(mark)+' ms',20,RED if mark else INK)
     txt(x+24,619,'落地头颈峰值',17,GREY);txt(x+163,617,f'{tr.f1:.0f} N',20)
     txt(x+313,619,'起身头颈峰值',17,GREY);txt(x+457,617,(f'{tr.f2:.0f} N'if t>2 else '—'),20,RED if tr.f2>180 else INK)
    p.line((639,74,639,653),fill='#d0d6d0',width=2)
    p.rectangle((0,655,1280,720),fill='#e2ede9');p.line((0,655,int(1280*t/end),655),fill=GREEN,width=4)
    txt(25,679,'MICRODUCK     /     SM30BL     ·     无护架     ·     MuJoCo    1×',17,DARK)
    txt(648,679,'5 ms 滑动平均    /    '+suite+'  ·  '+tag,17,GREY)
    txt(1046,679,'仿真动作，勿上实机',17,RED)
    if n==round((end-.92)*25):canvas.save(OUT/(mode+'_'+tag+'.png'))
    film.append_data(np.asarray(canvas))
if __name__=='__main__':make(sys.argv[1],'--preview'in sys.argv)
