from studio import *
def make(test=False):
 m,d,cam=build()
 with mj.Renderer(m,height=640,width=824,max_geom=2100) as ren,outvideo(OUT/('limits.mp4'if test else 'eight.mp4'))as film:
  for n,k in enumerate(['fl'] if test else ['fr','back','ff','right','left','prone','fb','fl']):
   ep=Trial('range_new','fl3') if test else Trial('nominal_new',k)
   end=12.5 if test else ep.j['settle']+3.52
   print(k,end,flush=True)
   for ix in range(round(end*25)):
    t=ix*.04;ep.frame(t)
    canvas=Image.new('RGB',(1280,720),BG);p=ImageDraw.Draw(canvas)
    def txt(x,y,s,sz,c=INK):write(p,x,y,s,sz,c)
    canvas.paste(ep.draw(m,d,cam,ren),(0,80));p.rectangle((0,0,1280,79),fill=DARK)
    txt(26,26,'MICRODUCK     /     P6C',25,WHITE)
    txt(400,30,('294 g 电池    /    7 ms 延迟     /     扭矩上限 92.3%'if test else 'SM30BL    ·    15 轴     /     235 g 电池     /     无护架'),18,MINT)
    txt(1020,29,'MuJoCo    ·    实时 1×',19,WHITE)
    txt(854,114,'扩展压力测试  /  range · fl3'if test else f'标准动作    /    {n+1:02d}    —    08',19,GREEN)
    txt(854,157,'左倾倒 · 未站起'if test else TITLES[k]+'起身',34);txt(1147,162,f'{t:.2f} s',24,GREY)
    p.line((855,218,1245,218),fill=BORDER)
    txt(854,242,ep.a,24,RED if test and '停止' in ep.a else GREEN)
    txt(854,316,'质心高度',18);txt(1115,311,f"{ep.cm[ep.i,2]*1000:.0f} mm",22)
    v=ep.cm[:round(end*1000):20,2]*1000
    graph(p,min(len(v)-1,int(t*50)),v,(854,355),386,83,260,GREEN)
    for r,(s,v) in enumerate([('落地头颈峰值',f'{ep.f1:.0f} N'),('起身头颈峰值',f'{ep.f2:.0f} N' if t>2 else '—'),('额外结构干涉',str(ep.other[ep.i])+' ms')]):
     txt(854,469+r*44,s,19);txt(1117,467+r*44,v,21)
    p.line((855,605,1242,605),fill=BORDER);txt(854,626,'力值按 5 ms 滑动平均计算',17,GREY)
    txt(854,665,'仿真验证，勿将动作直接发送到实机',17,RED)
    p.line((0,716,int(824*t/end),716),fill=GREEN,width=6)
    if n==0 and abs(t-8.08)<.01:canvas.save(OUT/('limits.png' if test else 'eight.png'))
    film.append_data(np.asarray(canvas))
if __name__=='__main__':make('--limits' in sys.argv)
