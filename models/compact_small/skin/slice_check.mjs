/* Desktop independent slicing smoke test for the separately placed skin pieces.
   Run node slice_check.mjs ENGINE_DIR DEFINITIONS_DIR OUTPUT_DIR [skin|frame|joint].
   ENGINE_DIR contains CuraEngine.js from npm @mosaicslicer/curaengine 0.0.3.
   DEFINITIONS_DIR contains 5.8.1/ and 5.11.0/, each with the two upstream files
   fdmprinter.def.json and fdmextruder.def.json. No machine G-code is distributed. */
import fs from "node:fs";
import path from "node:path";
import {createHash} from "node:crypto";
import {fileURLToPath} from "node:url";

const roots = process.argv.slice(2);
if (roots.length < 3 || roots.length > 4) throw new Error("Supply engine, definitions and output directories");
const [engineDir, definitionsDir, outputDir, category = "skin"] = roots;
if (!["skin","frame","joint"].includes(category)) throw new Error("Unknown category");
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
const printDir = path.resolve(pathHere, "../outputs", category, "print");
const settings = {
  layer_height:0.2, layer_height_0:0.2, machine_width:220, machine_depth:220,
  machine_height:250, machine_nozzle_size:0.4, line_width:0.4, wall_line_width:0.4,
  wall_line_count:category==="skin" ? 4 : 5, material_diameter:1.75,
  infill_line_distance:category==="skin" ? 3.2 : 1.2,
  top_layers:4, bottom_layers:4, machine_center_is_zero:false, center_object:true,
  support_type:"everywhere", support_angle:50, brim_line_count:10
};
const summary = {engine:"CuraEngine 5.11.0-alpha.0, @mosaicslicer/curaengine 0.0.3",
                 definition_tags:["5.8.1","5.11.0"], settings, category, recoveries:[], parts:[]};
const cachedPath=path.join(outputDir,"slice_check.json");
let prior=null;
if (fs.existsSync(cachedPath) && !process.env.ONLY_PART) {
  const parsed=JSON.parse(fs.readFileSync(cachedPath,"utf8"));
  if (parsed.engine===summary.engine && JSON.stringify(parsed.settings)===JSON.stringify(settings))
    prior=parsed.parts;
}
const noSupports = /camera_blank|face|eye_ring/;
for (const name of fs.readdirSync(printDir).filter(n=>n.endsWith(".stl")).sort()) {
  const part = name.slice(0,-4);
  if (process.env.ONLY_PART && part !== process.env.ONLY_PART) continue;
  const digest=createHash("sha256").update(fs.readFileSync(path.join(printDir,name))).digest("hex");
  const old=prior?.find(e=>e.name===part && e.sha256===digest && e.supports_enabled===!noSupports.test(part));
  if (old) {summary.parts.push(old); continue;}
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
  args.push("-e0","-j","/fdmextruder.def.json","-l","/part.stl","-o","/out.gcode");
  mod.callMain(args);
  const commands = mod.FS.readFile("/out.gcode",{encoding:"utf8"}) || stream.join("");
  const layers = [...commands.matchAll(/^;LAYER:(\d+)/mg)].length;
  const extrusions = [...commands.matchAll(/^G1[^\n]* E[\d.]+/mg)].length;
  const internalError = log.some(line=>line.includes("[error]"));
  if (!layers || !extrusions || internalError) throw new Error("Slicing failed: " + part + "\n" + log.filter(s=>s.includes("[error]")).join("\n") + "\n" + layers + " layers, " + extrusions + " extrusions");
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
  const result = {name:part, sha256, layers, g1_moves_with_e:extrusions, bounds_xy:bounds,
                  supports_enabled:trial.support_enable, adhesion:trial.adhesion_type,
                  support_paths:[...commands.matchAll(/^;TYPE:SUPPORT/mg)].length};
  summary.parts.push(result);
  console.log(JSON.stringify(result));
}
fs.mkdirSync(outputDir,{recursive:true});
fs.writeFileSync(path.join(outputDir,"slice_check.json"),JSON.stringify(summary,null,2)+"\n");
