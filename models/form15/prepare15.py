from pathlib import Path
p=Path('assemble15.py')
p.write_text(p.read_text().replace("('boost'if boost else '')","('open' if boost==2 else 'boost' if boost else '')"))
for name in ('render15.py','kit.py','tools15.py'):
 p=Path(name)
 p.write_text(p.read_text().replace('width/boost/d4_x0','width/open/d4_x0'))
p=Path('finaltest.py');s=p.read_text().replace('False,True)','False,2)').replace("    build('preload'","    build('B0',4,0,0,0,0,0,0,True,False,2)\n    build('preload'")
p.write_text(s)
p=Path('kit.py')
s=p.read_text().replace('    copy(D/\'links/README.md\',E/\'ankle_comparison.md\') if False else None',"""    for path in W.parent.glob('*.json'):
        copy(path,E/'structure'/path.name)
    copy(D/'width/boost/path.json',E/'rejected_path.json')
    for path in ('validation.json','simple_fcl.json','simple_tip.json','simple_grip.json'):
        assert (E/path).exists()
    for name in ('first','four','tolerance','latency','boosted','finalists','match','shin_options'):
        p=E/(name+'.json')
        if p.exists():
            (E/'screening').mkdir(exist_ok=True)
            p.replace(E/'screening'/p.name)
""")
p.write_text(s)
