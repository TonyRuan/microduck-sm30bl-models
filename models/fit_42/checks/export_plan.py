from joined import *
tested={r['seq']:r for r in read(HERE/'all.json')}
bolts=read(HERE/'all_bolts.json')
assert len(tested)==40 and max(r['peak_mm3'] for r in tested.values())<.0001
assert len(bolts)==144 and all(not (r['head'] or r['shaft'] or r['driver']) and (not r['long_approach'] or r['side']) for r in bolts)
assert all(not (r['contacts_mm3'] or r['head_entry_mm3']) for r in read(R/'print/audit/final_covers.json'))
notes={6:'先安装空的头部承架',5:'保持承架组不动时，喙模组从前向后移',11:'闭环后补锁，无相对移动',14:'第 3、4 孔侧向喂入',23:'第 3、4 孔侧向喂入',30:'先连接左腿',31:'托住整条左腿和腰梁，与右腿合拢',310:'预置 4 颗 M3 螺母与模拟载荷，临时托住',32:'先装躯壳左半',33:'再装躯壳右半，另锁 4 颗托架 M3×14',34:'躯干与颈部结合',35:'下喙先开 20°，装右头壳',36:'下喙维持 20°，装左头壳后回零',370:'面板锁 4 颗 M3×8 至预埋螺母',371:'先试配，最后点胶',372:'检查轴向座面，先试配',373:'先试配，最后点胶'}
for a,c in [(16,'先装俯仰桥'),(17,'从后方滑入，留意上一组螺帽'),(18,'从下方倾斜 11°，最后 4.4 mm 回正'),(19,'每下移 2 mm 同时后移 1 mm'),(20,'从下向上，注意驱动板上缘')]:notes[a]=notes[a+9]=c
def emit(file,rows):
    with (R/'print'/file).open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(rows)
out=[]
doc=[['装配步骤','旧接口号','接收件或另装件','相对固定件','接口','本步模组 M3×8 数量','从落座处退出的方向 XYZ（反向装入）','说明','随动组','固定组']]
check=[['装配步骤','原路径编号','移动件','检验行程参数 mm','采样位置数','峰值交叠 mm³','移动组几何数','固定组几何数','已在位模组螺钉数']]
side=[['装配步骤','孔号','孔中心装配坐标 mm','沿孔轴外法线','侧向退出单位向量（反向送入）','螺钉尖端高出孔口 mm']]
for row in assembled():
    k=row['seq']
    for a in ('projection_120mm','test_15mm'):row.pop(a,None)
    if k<=36:
        step={5:6,6:5}.get(k,k)
        spec=portspec[row['receiver'],row['joint']]
        row['center']=np.asarray(spec['holes']).mean(0).tolist()
        row['holes_mm']=np.array(spec['holes']).tolist()
        row['normal']=np.array(spec['normal']).tolist()
    else:
        step={310:'31A',370:37,371:38,372:39,373:40}[k]
        row.update(receiver=row['moving'][0],joint='trunk' if k==310 else 'head_L',center=[-52,0,176] if k==310 else [104,0,371])
    row.update(step=step,end_mm=tested[k]['end_mm'] if k!=11 else 0,note=notes.get(k,''))
    def fmt(x):return ' '.join(f'{t:.5f}' for t in x)
    for b in bolts:
        if k==b['seq'] and b['side']:
            side.append([step,b['hole'],fmt(row['holes_mm'][b['hole']-1]),fmt(row['normal']),fmt(unit(b['side']['outward'])),b['side']['above_seat_mm']])
    direction=fmt(unit(row['d'])) if 'd' in row else ('沿 −Z 并绕 X 倾斜，详见双髋说明' if row.get('tilt') else '补锁')
    doc.append([step,k if k<=36 else '',row['receiver'],row['joint'],row.get('port',''),4 if k<=36 else 0,direction,row['note'],' + '.join(row['moving']),' + '.join(row['fixed'])])
    if k!=11:
        a=tested[k];check.append([step,k,row['receiver'],a['end_mm'],a['poses'],round(a['peak_mm3'],9),a['moving_components'],a['fixed_components'],a['already_installed_bolts']])
    out.append(row)
assert len(out)==41 and len(side)==5
(R/'assembly/paths.json').write_text(json.dumps(out,indent=1,ensure_ascii=False)+'\n')
emit('接口装配次序.csv',doc);emit('合拢检查.csv',check);emit('膝部侧向送钉.csv',side)
print('samples',sum(r['poses'] for r in tested.values()),'peak',max(r['peak_mm3'] for r in tested.values()))
