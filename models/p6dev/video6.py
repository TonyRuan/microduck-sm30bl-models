from pathlib import Path
p=Path('P6/media/render.py')
s=Path('render5.py').read_text().replace('P5','P6')
s=s[:s.index(' from replay import')]+''' titles={'ff':'前跌  ·  屈腿缓冲','fb':'后跌  ·  仰转俯','fl':'左侧倾倒','fr':'右侧倾倒','prone':'俯卧  ·  收腿承重','back':'仰卧  ·  双腿错峰','left':'左侧卧  ·  转身','right':'右侧卧  ·  转身','afterwalk':'仰卧起身后行走','challenge':'扰动复测  ·  未站稳'}
 episodes={'getup':['ff','fb','fl','fr','prone','back','left','right'],'walk':['afterwalk'],'limit':['challenge']}
''' +s[s.index(' fps=25'):]
s=s.replace('for no,(tag,title,start,end) in enumerate(episodes[kind]):','for no,tag in enumerate(episodes[kind]):').replace("base=D/'verified';z=", "base=D/('failed'if kind=='limit'else 'verified');z=")
s=s[:s.index('   if start<0:')]+'''   title=titles[tag];start=0
   end=min(len(q)/1000,3.4+j['settle'])if kind=='getup'else len(q)/1000
   if kind=='limit':end=min(end,10.2)
''' +s[s.index('   smooth='):]
s=s.replace("peak=np.maximum.accumulate(z['stop'].max(axis=1))","peak=np.maximum.accumulate(z['stop'].max(axis=1));maxhead=np.maximum.accumulate(smooth)")
s=s.replace("cam.azimuth={'fl':133,'right':52,'pushL1':124,'back':104}.get(tag,115);cam.elevation=-12;cam.distance=.99","cam.azimuth={'fl':137,'fr':50,'right':58,'left':125,'fb':116,'back':122,'afterwalk':122}.get(tag,114);cam.elevation=-14;cam.distance=.90")
s=s.replace("cam.lookat[:]=[cx,cy,.203]", "cam.lookat[:]=[cx,cy,.188]")
s=s.replace("label={'brace':'侧倒缓冲'","label={'turn':'错峰摆腿翻身','side':'侧卧转仰卧','hold':'双足承重','reject':'交接失败，停止','brace':'落地缓冲'")
s=s.replace("elif stage in ('front','back')","elif stage in ('front','hold')")
s=s[:s.index("    info=")]+'''    info=f"{no+1:02d} / {len(episodes[kind]):02d}     ·     3.393 kg     ·     电池 235 g"
    if kind=='limit':info=f"扰动   /   电池 {j['g']} g   /   延迟 {j['lag']} ms"
''' +s[s.index('    text(791,28'):]
s=s.replace("if stage=='stop'","if stage=='reject'").replace("头颈触地力  /  5 ms 均值","头颈触地峰值  /  5 ms").replace('smooth[ix] if','maxhead[ix] if').replace("累计实体相交","连杆相交采样").replace("text(997,147","text(1001,147")
s=s[:s.index('    notes=')]+'''    notes=['存在实体干涉','仅作失败诊断'] if head else (['扰动下未站稳','该段保留真实失败过程'] if not j['getup'] else ['撑起阶段仍有止挡承力','仅供仿真  ·  禁止实机回放'])
''' +s[s.index('    for line,n in'):];s=s.replace("if abs(t-2.4)<.01 or (t<0 and old is None)","if abs(t-(end-0.72 if kind=='walk' else (3.48 if tag=='ff' else 2.4)))<.022")
p.write_text(s)
