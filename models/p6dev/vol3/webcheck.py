from pathlib import Path
import tempfile,subprocess,re,json
D=Path(__file__).resolve().parent
app='/Applications/Google Chrome.app/Contents/MacOS/Google Chrome'
test="""<script>
try{for (let n=0;n<27;n++){pick(n);for(let m of [0,1]){setmode(m);for(let k=0;k<3;k++){axis(k);redraw();if(mode&&pt.length/3<x.variables)throw 'points';if(mode&&rh.length!==x.iterations*x.variables)throw 'rho';}}}
setmode(0);pick(0);axis(0);pos.value=26;redraw();
document.body.setAttribute("data-status","ok-27");}catch(e){document.body.setAttribute('data-status','fail-'+e)}</script>"""
with tempfile.TemporaryDirectory()as dr:
 p=Path(dr)/'check.html';p.write_text((D/'index.html').read_text().replace('</html>',test+'</html>'))
 t=subprocess.run([app,'--headless','--disable-background-networking','--disable-extensions','--no-first-run','--no-default-browser-check','--disable-gpu','--disable-sync','--user-data-dir='+dr+'/profile','--window-size=1210,1190','--screenshot='+str(D/'webcheck.png'),'--dump-dom',p.as_uri()],capture_output=True,timeout=120)
 r=re.findall('data-status="([^"]+)"',t.stdout.decode());print(r,t.returncode,t.stderr[-360:])
 assert 'ok-27' in r
