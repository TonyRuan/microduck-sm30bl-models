from pathlib import Path
p=Path('assemble15.py')
s=p.read_text().replace('def paths(d,x,b):','def paths(d,x,b,boost=False):').replace("return D/'width'/f'd{d:g}","return D/'width'/('boost'if boost else '')/f'd{d:g}").replace('rail=False):','rail=False,boost=False):').replace('ws,ns=paths(d,x,b);','ws,ns=paths(d,x,b,boost);').replace("ws.name+'_col_'","('boost'if boost else '')+ws.name+'_col_'").replace('rail=rail,extra','rail=rail,boost=boost,extra')
p.write_text(s)
for k in ['balance.py','check15.py']:
 p=Path(k);p.write_text(p.read_text().replace('ws,ns=paths(d,x,b)',"ws,ns=paths(d,x,b,p.get('boost',False))"))
