"""Offline small-signal step analysis, Python 3. No connection to any device."""
import argparse,csv,io,json,math,statistics
from pathlib import Path
median=statistics.median

def read(a):
    raw=a.file.read_bytes()
    try:text=raw.decode("utf-8-sig")
    except UnicodeDecodeError:text=raw.decode("gb18030")
    sep=max(",;\t",key=lambda c:text.splitlines()[0].count(c))
    rows=list(csv.DictReader(io.StringIO(text),delimiter=sep))
    if not rows:raise ValueError("空 CSV")
    keys=rows[0].keys()
    for k in (a.time,a.cmd,a.pos):
        if k not in keys:raise ValueError(f"缺少 {k}，实际列名为 {list(keys)}")
    if a.id_col in keys:
        ids={r[a.id_col] for r in rows}
        if len(ids)>1 and a.id is None:raise ValueError("多个设备，请用 --id 指定一个")
        if a.id is not None:rows=[r for r in rows if r[a.id_col]==a.id]
    elif a.id is not None:raise ValueError("缺少 ID 列")
    if len(rows)<20:raise ValueError("有效采样过少")
    def values(k,s=1.):
        z=[float(r[k])*s for r in rows]
        if not all(map(math.isfinite,z)):raise ValueError(f"{k} 有非有限值")
        return z
    t=values(a.time,a.ms_per_unit)
    u=values(a.cmd,a.deg_per_unit)
    y=values(a.pos,a.deg_per_unit)
    v=values(a.voltage,a.volts_per_unit) if a.voltage in keys else None
    if min(a.ms_per_unit,a.deg_per_unit,a.min_step)<=0:raise ValueError("单位倍率和最小阶跃必须为正")
    if any(b<=c for c,b in zip(t,t[1:])):raise ValueError("时间必须严格递增，请先处理重复时间戳")
    if any(abs(b-c)>180 for z in (u,y) for c,b in zip(z,z[1:])):raise ValueError("角度疑似跨零，请先展开角度")
    synthetic=any("synthetic" in str(r.get("source","")).lower() for r in rows)
    return t,u,y,v,synthetic

def stats(z):
    if not z:return None
    m=median(z)
    return dict(median=m,mad=median([abs(x-m)for x in z]),min=min(z),max=max(z))

def analyze(a):
    t,u,y,v,fake=read(a)
    dt=[b-c for c,b in zip(t,t[1:])]
    d=median(dt)
    edges=[0]+[i for i in range(1,len(u)) if abs(u[i]-u[i-1])>=a.min_step]+[len(u)]
    steps=[];skip=[];warnings=[]
    for left,i,right in zip(edges,edges[1:],edges[2:]):
        def reject(reason):skip.append(dict(time_ms=t[i],reason=reason))
        if min(i-left,right-i)<8:
            reject("平台采样不足");continue
        pre=max(left,i-max(4,(i-left)//4));post=right-max(4,(right-i)//4)
        a0=median(u[pre:i]);a1=median(u[post:right]);du=a1-a0
        if abs(du)<a.min_step or any(abs(u[j]-(a0 if j<i else a1))>.1*a.min_step for j in range(pre,right)):
            reject("指令平台不平");continue
        b0=median(y[pre:i]);b1=median(y[post:right]);dy=b1-b0
        if abs(dy)<.15*a.min_step or any(abs(y[j]-(b0 if j<i else b1))>max(.06*abs(dy),.06) for j in list(range(pre,i))+list(range(post,right))):
            reject("反馈太小或未稳态");continue
        if max(dt[i-1:right-1])>3*d:
            reject("采样中断");continue
        z=[(q-b0)/dy for q in y[i:right]]
        def crossing(level):
            for j in range(len(z)-1):
                if min(z[j:j+2])>=level:
                    if not j:return 0.
                    return t[i+j-1]-t[i]+(t[i+j]-t[i+j-1])*(level-z[j-1])/(z[j]-z[j-1])
        lo,mid,hi=map(crossing,[.1,.5,.9])
        if lo is None or mid is None or hi is None or hi<=lo:
            reject("阈值交越无法解析");continue
        tau=(hi-lo)/math.log(9)
        delay=lo+math.log(.9)*tau
        pred=[1-math.exp(-max(0.,t[j]-t[i]-delay)/tau) for j in range(i,right)]
        fit=math.sqrt(sum((p-q)**2 for p,q in zip(pred,z))/len(z))*abs(dy)
        steps.append(dict(time_ms=t[i],start_deg=a0,target_deg=a1,final_deg=b1,gain=dy/du,
            t10_ms=lo,t50_ms=mid,t90_ms=hi,rise_ms=hi-lo,delay_fit_ms=delay,tau_ms=tau,
            overshoot_pct=max(0.,max(z)-1)*100,fit_rms_deg=fit,
            voltage_min_V=min(v[i:right])if v else None))
    if not steps:raise ValueError("没有可用阶跃。需要包含静止平台的往复记录，检查单位、采样率和 --min-step")
    get=lambda key:[z[key]for z in steps]
    both={z['target_deg']>z['start_deg']for z in steps}
    sign=1 if median(get('gain'))>0 else -1
    if len(both)<2 or len(steps)<4:warnings.append("双向样本不足")
    if any(x*sign<=0 for x in get('gain')):warnings.append("方向不一致，检查通道或数据")
    if median(get('rise_ms'))<5*d:warnings.append("上升过程不足五个采样间隔")
    if median(get('delay_fit_ms'))<2*d:warnings.append("时延低于两帧尺度，无法可靠分辨")
    if max(get("overshoot_pct"))>10:warnings.append("明显超调，单阶模型可能不适用")
    if skip:warnings.append("存在未采用的指令边沿，请查看 skipped")
    errors=[q['final_deg']-sign*q['target_deg'] for q in steps]
    offset=median(errors)
    result=dict(source="SYNTHETIC / 合成测试" if fake else "用户导入 CSV，来源未经核验",
        n=len(t),sample_interval_ms=stats(dt),voltage_V=stats(v)if v else None,
        accepted=len(steps),feedback_sign_relative_to_command=sign,offset_deg=offset,
        abs_error_after_sign_offset_deg=stats([abs(x-offset)for x in errors]),
        summary={k:stats(get(k))for k in ('gain','t10_ms','t50_ms','t90_ms','rise_ms','delay_fit_ms','tau_ms','overshoot_pct','fit_rms_deg')},
        warnings=warnings,steps=steps,skipped=skip,scope="仅限无载小幅信号响应。时延包含采样及通信，不能推导力矩或带载增益。")
    return result
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('file',type=Path);p.add_argument('--out',type=Path)
    for k,v in [('time','time_ms'),('cmd','target_deg'),('pos','actual_deg'),('voltage','voltage_V'),('id-col','id'),('id',None)]:
        p.add_argument('--'+k,default=v)
    for k,v in [('ms-per-unit',1.),('deg-per-unit',1.),('volts-per-unit',1.),('min-step',.5)]:
        p.add_argument('--'+k,type=float,default=v)
    a=p.parse_args()
    try:
        result=analyze(a)
        if a.out and a.out.resolve()==a.file.resolve():raise ValueError("输出不能覆盖输入 CSV")
    except (ValueError,TypeError,KeyError,OSError,IndexError) as e:p.error(str(e))
    text=json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)
    if a.out:a.out.write_text(text+'\n',encoding='utf8')
    else:print(text)
if __name__=='__main__':main()
