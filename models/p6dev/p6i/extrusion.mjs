/* Adapted from this project's fit_42/print/audit/slice.mjs.
   Run compare.py with the same local CuraEngine WASM folder and Cura definitions;
   only per-material motion statistics are retained, no printer commands. */
import fs from "node:fs";
import path from "node:path";
import {createHash} from "node:crypto";
import {fileURLToPath} from "node:url";

const [engineDir, definitionsDir, category, singlePart, modeName] = process.argv.slice(2);
if (!engineDir || !definitionsDir || !["thigh","frame","joint","skin","tray","fit"].includes(category))
  throw new Error("Supply engine directory, definition directory and part group");
const packageSource = fs.readFileSync(path.join(engineDir, "CuraEngine.js"));
globalThis.window = {};
const engine = (await import("data:text/javascript;base64," + packageSource.toString("base64"))).default;

function copyDefaults(settings, dest) {
  for (const [key, item] of Object.entries(settings)) {
    if (item.type !== "category" && "default_value" in item) {
      dest[key] = {label:key, type:item.type, default_value:item.default_value};
    }
    if (item.children) copyDefaults(item.children, dest);
  }
}

function machineDefinition(name) {
  const defaults = {};
  let last;
  for (const tag of ["5.8.1", "5.11.0"]) {
    last = JSON.parse(fs.readFileSync(path.join(definitionsDir, tag, name)));
    copyDefaults(last.settings || {}, defaults);
  }
  if (Object.keys(defaults).length) last.settings = defaults;
  return JSON.stringify(last);
}

const pathHere = path.dirname(fileURLToPath(import.meta.url));
const printDir = path.resolve(pathHere,process.argv[7]);
const settings = {
  layer_height:0.2, layer_height_0:0.2, machine_width:220, machine_depth:220,
  machine_height:250, machine_nozzle_size:0.4, line_width:0.4, wall_line_width:0.4,
  wall_line_count:category==="skin" ? 4 : 5, material_diameter:category==="frame"?2.85:1.75,
  infill_line_distance:category==="skin" ? 3.2 : 1.2,
  top_layers:4, bottom_layers:4, machine_center_is_zero:false, center_object:true,
  support_type:"everywhere", support_angle:50, brim_line_count:10
};
if (!singlePart || !modeName) throw Error("Must supply a key and a profile");
const [walls,tops,pct,support] = {face15:[3,3,15,false],thin15:[3,4,15,true],fit35:[5,4,35,false],grid35:[5,4,35,true],hip67:[5,4,80/1.2,true],skin15:[4,4,15,true],flat25:[4,4,25,false],shell12:[2,3,12,true]}[modeName];
Object.assign(settings,{wall_line_count:walls,top_layers:tops,bottom_layers:tops,material_diameter:1.75,infill_pattern:'grid',infill_sparse_density:pct,infill_line_width:0.4,infill_line_distance:80/pct});
const noSupports = {test:()=>!support};
for (const name of fs.readdirSync(printDir).filter(n=>n.endsWith(".stl")).sort()) {
  const part = name.slice(0,-4);
  if(singlePart && singlePart!==part)continue;
  const log = [];
  const stream = [];
  // The JS port sends G-code via the registered callback in some builds.
  globalThis[""] = item => {if (typeof item === "string") stream.push(item);};
  const mod = await engine({print:line=>log.push(line), printErr:line=>log.push(line)});
  for (const file of ["fdmprinter.def.json","fdmextruder.def.json"]) {
    mod.FS.writeFile("/"+file, machineDefinition(file));
  }
  const bytes = fs.readFileSync(path.join(printDir,part+".stl"));
  const sha256 = createHash("sha256").update(bytes).digest("hex");
  mod.FS.writeFile("/part.stl", bytes);
  const trial = {...settings, support_enable:!noSupports.test(part),
                 adhesion_type:noSupports.test(part) ? "none" : "brim"};
  const args = ["slice","-d","/","-j","/fdmprinter.def.json"];
  for (const [key, value] of Object.entries(trial)) args.push("-s",key+"="+value);
  args.push("-e0","-j","/fdmextruder.def.json","-s","material_diameter="+settings.material_diameter,"-l","/part.stl","-o","/out.gcode");
  mod.callMain(args);
  const commands = mod.FS.readFile("/out.gcode",{encoding:"utf8"}) || stream.join("");
  const lengths = {};
  let layer=-1;const partLayers = {};const first={};let mode='unclassified', e=0, relative=false, activeLayer=false;
  for (const line of commands.split("\n")) {
    if(line.startsWith(";LAYER:")){activeLayer=true;layer=Number(line.slice(7));}
    if(line.startsWith(";TYPE:"))mode=line.slice(6).trim();
    if(line.startsWith("M82"))relative=false;
    if(line.startsWith("M83"))relative=true;
    const raw=line.match(/\bE(-?[0-9.]+)/);
    if(!raw)continue;
    const val=Number(raw[1]);
    if(line.startsWith("G92")){e=val;continue;}
    if(!/^G[01] /.test(line))continue;
    const diff=relative?val:val-e;
    e=relative?e+val:val;
    if(activeLayer && diff>0 && / [XY][-0-9]/.test(line)) {
     lengths[mode]=(lengths[mode]||0)+diff;
     if (layer===0) first[mode]=(first[mode]||0)+diff;
     if (/^(WALL-INNER|WALL-OUTER|SKIN|FILL|GAP-FILL|IRONING)$/.test(mode))partLayers[layer]=1;
    }
  }
  const partLength=Object.entries(lengths).filter(([k])=> /^(WALL-INNER|WALL-OUTER|SKIN|FILL|GAP-FILL|IRONING)$/.test(k)).reduce((acc,[k,v])=>acc+v,0);
  const mass=partLength*Math.PI*(settings.material_diameter/2)**2*1.27/1000;
  const layers = [...commands.matchAll(/^;LAYER:(\d+)/mg)].length;
  const extrusions = [...commands.matchAll(/^G1[^\n]* E[\d.]+/mg)].length;
  const internalError = log.some(line=>line.includes("[error]"));
  if (!layers || !extrusions || internalError) throw new Error("Slicing failed: " + part + " " + JSON.stringify(log.filter(x=>x.includes("[error]"))));
  const bounds = [[Infinity,Infinity],[-Infinity,-Infinity]];
  for (const move of commands.matchAll(/^G[01] .+$/mg)) {
    for (const [i,axis] of ["X","Y"].entries()) {
      const value=move[0].match(new RegExp("\\b"+axis+"(-?[\\d.]+)"));
      if (!value) continue;
      const coord=Number(value[1]);
      bounds[0][i]=Math.min(bounds[0][i],coord);
      bounds[1][i]=Math.max(bounds[1][i],coord);
    }
  }
  if ([...bounds[0],...bounds[1]].some(x=>x<0 || x>220)) throw new Error("Off-bed paths: "+part);
  const total_g=Object.values(lengths).reduce((a,b)=>a+b,0)*Math.PI*(settings.material_diameter/2)**2*1.27/1000;
  const skips=Array.from({length:layers},(_,i)=>i).filter(i=>!partLayers[i]);
  const result = {check:3,skips,first,total_g,profile:modeName, settings:trial, name:part, sha256, layers, lengths, mass, g1_moves_with_e:extrusions, bounds_xy:bounds,
                  supports_enabled:trial.support_enable, adhesion:trial.adhesion_type,
                  support_paths:[...commands.matchAll(/^;TYPE:SUPPORT/mg)].length};

  // Printed material as a collection of uniformly weighted line segments,
  // arc length parametric exact first and second moments. Excludes supports.
  const box=[[Infinity,Infinity,Infinity],[-Infinity,-Infinity,-Infinity]];
  for(let tr=0;tr<bytes.readUInt32LE(80);tr++) for(let n=0;n<3;n++) for(let j=0;j<3;j++){
     const a=bytes.readFloatLE(84+tr*50+12+n*12+4*j);
     box[0][j]=Math.min(box[0][j],a); box[1][j]=Math.max(box[1][j],a);
  }
  const center=[110-(box[0][0]+box[1][0])/2,110-(box[0][1]+box[1][1])/2,-box[0][2]];
  const vmin=[Infinity,Infinity,Infinity],vmax=[-Infinity,-Infinity,-Infinity],pos=[0,0,0],u=[0,0,0],S=Array.from(u,()=>[0,0,0]);
  let w=0,segments=0,te=0,rel=false,active=false,kind;
  for(const ln of commands.split("\n")){
    if(ln.startsWith(';LAYER:'))active=true;
    if(ln.startsWith(';TYPE:'))kind=ln.slice(6).trim();
    if(ln.startsWith('M82'))rel=false;
    if(ln.startsWith('M83'))rel=true;
    if(ln.startsWith('G91'))throw Error("Relative xyz not supported");
    if(!/^(G0 |G1 |G92 )/.test(ln))continue;
    const prev=pos.slice();let de=0;
    for(const hit of ln.matchAll(/\b([XYZE])(-?[0-9.]+)/g)){
      const j="XYZE".indexOf(hit[1]),x=Number(hit[2]);
      if(j===3){de=rel?x:x-te;te=ln.startsWith("G92")||!rel?x:te+x;}
      else pos[j]=x-center[j]-(j===2?.5*trial.layer_height:0);
    }
    if(!active||de<=0||!(/ [XY][-0-9]/.test(ln))||ln.startsWith('G92')||!(/^(WALL-INNER|WALL-OUTER|SKIN|FILL|GAP-FILL|IRONING)$/.test(kind)))continue;
    w+=de;segments++;
    for(let j=0;j<3;j++){
      vmin[j]=Math.min(vmin[j],pos[j],prev[j]);vmax[j]=Math.max(vmax[j],pos[j],prev[j]);u[j]+=de*(pos[j]+prev[j])/2;
      for(let k=0;k<3;k++)S[j][k]+=de*((pos[j]+prev[j])*(pos[k]+prev[k])*.25+(pos[j]-prev[j])*(pos[k]-prev[k])/12);
    }
  }
  if(Math.abs(w-partLength)>1e-5)throw Error('Mismatch in deposited mass');
  const centroid_mm=u.map(x=>x/w),C=S.map((row,j)=>row.map((v,k)=>v/w-centroid_mm[j]*centroid_mm[k])),trace=C[0][0]+C[1][1]+C[2][2];
  const unit_inertia_m2=C.map((row,j)=>row.map((v,k)=>((j===k?trace:0)-v)*1e-6));
  const boundErr=box[0].map((x,i)=>Math.round(1000*((vmax[i]+vmin[i]-x-box[1][i])/2))/1000);
  result.moments={centroid_mm,unit_inertia_m2,segments,box,depositionBounds:[vmin,vmax],boundErr,filament_mm:w};
  console.log(JSON.stringify(result));
}
