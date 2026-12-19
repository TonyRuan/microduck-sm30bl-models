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
const sourceRoot = fs.existsSync(path.join(pathHere,"print_sources/STL")) ? "print_sources/STL" : "../../../fit_42/print/STL";
const printDir = path.resolve(pathHere,sourceRoot,category);
const outputDir=pathHere;
const settings = {
  layer_height:0.2, layer_height_0:0.2, machine_width:220, machine_depth:220,
  machine_height:250, machine_nozzle_size:0.4, line_width:0.4, wall_line_width:0.4,
  wall_line_count:category==="skin" ? 4 : 5, material_diameter:category==="frame"?2.85:1.75,
  infill_line_distance:category==="skin" ? 3.2 : 1.2,
  top_layers:4, bottom_layers:4, machine_center_is_zero:false, center_object:true,
  support_type:"everywhere", support_angle:50, brim_line_count:10
};
if (!singlePart || !modeName) throw Error("Must supply a key and a profile");
if (modeName==="shell12") Object.assign(settings,{wall_line_count:2,top_layers:3,bottom_layers:3,infill_pattern:"grid",infill_sparse_density:12,infill_line_width:0.4,infill_line_distance:80/12});
else if (modeName!=="original"){
  if (modeName!=="grid15" && modeName!=="grid35" && modeName!=="lines100" && modeName!=="all175" && modeName!=="solidGridTest") throw Error("Unknown profile");
  settings.material_diameter=1.75;
  if (modeName!=="all175") {
    const pct=Number(modeName.match(/\d+/)?.[0]||100);
    const grid=modeName.startsWith("grid") || modeName==="solidGridTest";
    Object.assign(settings,{infill_pattern:grid?"grid":"lines",infill_sparse_density:pct,
      infill_line_width:0.4, infill_line_distance:(grid?2:1)*0.4*100/pct});
  }
}
const summary = {engine:"CuraEngine 5.11.0-alpha.0, @mosaicslicer/curaengine 0.0.3",
                 definition_tags:["5.8.1","5.11.0"], settings, category, recoveries:[], parts:[]};
const noSupports = /foot|coupon|^G[12]_/i;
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
  let mode='unclassified', e=0, relative=false, activeLayer=false;
  for (const line of commands.split("\n")) {
    if(line.startsWith(";LAYER:"))activeLayer=true;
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
    if(activeLayer && diff>0 && / [XY][-0-9]/.test(line)) lengths[mode]=(lengths[mode]||0)+diff;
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
  const result = {profile:modeName, settings:trial, name:part, sha256, layers, lengths, mass, g1_moves_with_e:extrusions, bounds_xy:bounds,
                  supports_enabled:trial.support_enable, adhesion:trial.adhesion_type,
                  support_paths:[...commands.matchAll(/^;TYPE:SUPPORT/mg)].length};
  summary.parts.push(result);
  console.log(JSON.stringify(result));
}
fs.mkdirSync(outputDir,{recursive:true});
if (!singlePart) fs.writeFileSync(path.join(outputDir,category+"_slices.json"),JSON.stringify(summary,null,2)+"\n");
